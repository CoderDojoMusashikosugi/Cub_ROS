#!/usr/bin/env python3
"""rosbag2 の中で、トピックが途切れた区間（何秒から何秒まで出ていないか）を一覧にする。

使い方（Cub_ROS の Docker コンテナの中で）:
    python3 find_topic_gaps.py <bag のディレクトリ> [--gap-factor 5] [--min-gap 0.3]

出力:
    - トピックごとの通常の周期（中央値）と、途切れた区間（bag 先頭からの秒・時刻・長さ）
    - /wheel_positions のうち、data[0]・data[1] が他の要素と同じ値で wheel_odometry（cub4）が
      不正と判断する区間（4 要素のときだけ。mcub 系は 2 要素なので判定しない）
    - /mros_debug_topic（M5Atom のエラー文）を時刻つきで
    - /cmd_vel_atom で動く指令が出ているのに /wheel_positions の値が変わらない区間（車輪ごと）

時刻は rosbag2 recorder が受け取った時刻。micro-ROS Agent から recorder までで
落ちたメッセージも途切れとして数える。

ROS が無い環境では `python3 find_topic_gaps.py --self-test` で判定ロジックだけ確かめられる。
"""
import argparse
import datetime
import statistics
import sys

# 途切れを見たいトピック。コードから選んだもの。
WATCHED_TOPICS = (
    "/wheel_positions",   # M5Atom → wheel_odometry（ホイールオドメトリの元）
    "/cmd_vel_atom",      # PC → M5Atom の速度指令（止まっていたら指令側の問題）
    "/mros_debug_topic",  # M5Atom のエラー文（DDSM210 の読み出し失敗など）
    "/imu/data_raw",      # EKF の yaw の元
    "/velodyne_points",   # NDT の入力
    "/livox/livox/lidar",
    "/um982_node/fix",
    "/um982_node/fix_secondary",
)
# 不定期に出るのが正常なトピック。途切れは数えず、中身だけ出す。
EVENT_TOPICS = ("/mros_debug_topic",)
NANOSECONDS_PER_SECOND = 1e9
# cub4 のファーム（wh_pos_timer_callback）での /wheel_positions の並び
CUB4_WHEEL_NAMES = ("左後輪", "右後輪", "左前輪", "右前輪")
# これより大きい指令を「動く指令」とみなす
MOVING_LINEAR_SPEED = 0.02   # [m/s]
MOVING_ANGULAR_SPEED = 0.05  # [rad/s]
# これより古い指令は無効とみなす（M5Atom も一定時間指令が無いと止まる）
COMMAND_VALID_SECONDS = 0.5


def find_gaps(timestamps_seconds, gap_factor, minimum_gap_seconds):
    """通常周期（中央値）の gap_factor 倍以上、かつ minimum_gap_seconds 以上空いた区間と、そのしきい値を返す。"""
    if len(timestamps_seconds) < 3:
        return None, None, []
    intervals = [later - earlier for earlier, later in zip(timestamps_seconds, timestamps_seconds[1:])]
    typical_interval = statistics.median(intervals)
    threshold = max(typical_interval * gap_factor, minimum_gap_seconds)
    gaps = [
        (earlier, later)
        for earlier, later in zip(timestamps_seconds, timestamps_seconds[1:])
        if later - earlier >= threshold
    ]
    return typical_interval, threshold, gaps


def has_duplicated_wheel_value(values):
    """wheel_odometry(cub4) の isElementInVector と同じ判定: data[0]・data[1] が他の要素と重複していたら不正。"""
    if len(values) < 4:
        return False
    return values.count(values[0]) >= 2 or values.count(values[1]) >= 2


def is_moving_command(linear_speed, angular_speed):
    return abs(linear_speed) > MOVING_LINEAR_SPEED or abs(angular_speed) > MOVING_ANGULAR_SPEED


def find_frozen_wheels(wheel_samples, command_samples, minimum_frozen_seconds):
    """動く指令が出ているのに値が変わらない区間を、車輪ごとに (車輪番号, 開始, 終了) で返す。

    wheel_samples: [(時刻, [値...])]、command_samples: [(時刻, 並進速度, 角速度)]。どちらも時刻順。
    区間の開始は値が変わらなくなった最初の受信時刻、終了は値が変わった時刻か指令が止まった時刻。
    """
    frozen_ranges = []
    if not wheel_samples:
        return frozen_ranges
    wheel_count = len(wheel_samples[0][1])
    frozen_since = [None] * wheel_count
    previous_values = list(wheel_samples[0][1])
    command_index = -1

    def close_range(wheel_index, end_time):
        if frozen_since[wheel_index] is not None and end_time - frozen_since[wheel_index] >= minimum_frozen_seconds:
            frozen_ranges.append((wheel_index, frozen_since[wheel_index], end_time))
        frozen_since[wheel_index] = None

    for timestamp, values in wheel_samples[1:]:
        while command_index + 1 < len(command_samples) and command_samples[command_index + 1][0] <= timestamp:
            command_index += 1
        is_commanded = (
            command_index >= 0
            and timestamp - command_samples[command_index][0] <= COMMAND_VALID_SECONDS
            and is_moving_command(command_samples[command_index][1], command_samples[command_index][2])
        )
        for wheel_index in range(min(wheel_count, len(values))):
            is_unchanged = values[wheel_index] == previous_values[wheel_index]
            if is_commanded and is_unchanged:
                if frozen_since[wheel_index] is None:
                    frozen_since[wheel_index] = timestamp
            else:
                close_range(wheel_index, timestamp)
        previous_values = list(values)
    last_timestamp = wheel_samples[-1][0]
    for wheel_index in range(wheel_count):
        close_range(wheel_index, last_timestamp)
    return sorted(frozen_ranges, key=lambda frozen_range: frozen_range[1])


def merge_into_ranges(timestamps_seconds, join_within_seconds=0.5):
    """近い時刻をまとめて (開始, 終了, 件数) の区間にする。"""
    ranges = []
    for timestamp in timestamps_seconds:
        if ranges and timestamp - ranges[-1][1] <= join_within_seconds:
            start, _, count = ranges[-1]
            ranges[-1] = (start, timestamp, count + 1)
        else:
            ranges.append((timestamp, timestamp, 1))
    return ranges


def format_time(seconds_since_epoch, bag_start_seconds):
    wall_clock = datetime.datetime.fromtimestamp(seconds_since_epoch).strftime("%H:%M:%S.%f")[:-3]
    return f"{seconds_since_epoch - bag_start_seconds:9.3f}s ({wall_clock})"


def read_bag(bag_path):
    """トピックごとの受信時刻[s]と、中身が要るトピックのメッセージを読む。"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Int32MultiArray, String

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id=""),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    available_topics = {metadata.name for metadata in reader.get_all_topics_and_types()}
    timestamps_by_topic = {topic: [] for topic in WATCHED_TOPICS if topic in available_topics}
    # カメラ画像など対象外の大きなメッセージを Python まで読まない
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(timestamps_by_topic)))
    invalid_wheel_timestamps = []
    debug_messages = []
    wheel_samples = []
    command_samples = []
    while reader.has_next():
        topic, serialized, timestamp_nanoseconds = reader.read_next()
        if topic not in timestamps_by_topic:
            continue
        timestamp_seconds = timestamp_nanoseconds / NANOSECONDS_PER_SECOND
        timestamps_by_topic[topic].append(timestamp_seconds)
        if topic == "/wheel_positions":
            values = list(deserialize_message(serialized, Int32MultiArray).data)
            wheel_samples.append((timestamp_seconds, values))
            if has_duplicated_wheel_value(values):
                invalid_wheel_timestamps.append(timestamp_seconds)
        elif topic == "/cmd_vel_atom":
            command = deserialize_message(serialized, Twist)
            command_samples.append((timestamp_seconds, command.linear.x, command.angular.z))
        elif topic == "/mros_debug_topic":
            debug_messages.append((timestamp_seconds, deserialize_message(serialized, String).data))
    missing_topics = [topic for topic in WATCHED_TOPICS if topic not in available_topics]
    return timestamps_by_topic, invalid_wheel_timestamps, debug_messages, missing_topics, wheel_samples, command_samples


def report(bag_path, gap_factor, minimum_gap_seconds, minimum_frozen_seconds):
    (timestamps_by_topic, invalid_wheel_timestamps, debug_messages, missing_topics,
     wheel_samples, command_samples) = read_bag(bag_path)
    all_timestamps = [timestamp for timestamps in timestamps_by_topic.values() for timestamp in timestamps]
    if not all_timestamps:
        print("対象のトピックが bag に入っていません:", ", ".join(WATCHED_TOPICS))
        return
    bag_start = min(all_timestamps)
    bag_end = max(all_timestamps)
    print(f"bag: {bag_path}  長さ {bag_end - bag_start:.1f}s")
    if missing_topics:
        print("bag に無いトピック:", ", ".join(missing_topics))

    for topic, timestamps in timestamps_by_topic.items():
        if topic in EVENT_TOPICS:
            continue
        print(f"\n== {topic}  {len(timestamps)} 件")
        typical_interval, threshold, gaps = find_gaps(timestamps, gap_factor, minimum_gap_seconds)
        if typical_interval is None:
            print("   件数が少なすぎて判定できません")
            continue
        print(f"   通常の周期 {typical_interval * 1000:.1f} ms、途切れ {len(gaps)} 回")
        if timestamps[0] - bag_start >= threshold:
            print(f"   bag 開始から {timestamps[0] - bag_start:.3f}s 出ていない")
        for gap_start, gap_end in gaps:
            print(f"   {format_time(gap_start, bag_start)} 〜 {format_time(gap_end, bag_start)}  {gap_end - gap_start:.3f}s 出ていない")
        if bag_end - timestamps[-1] >= threshold:
            print(f"   {format_time(timestamps[-1], bag_start)} 以降、bag の終わりまで出ていない")

    if "/wheel_positions" in timestamps_by_topic:
        print(f"\n== /wheel_positions の不正値（data[0]・data[1] が他と同じ値。4 要素の cub4 のときだけ判定）  {len(invalid_wheel_timestamps)} 件")
        for range_start, range_end, count in merge_into_ranges(invalid_wheel_timestamps):
            print(f"   {format_time(range_start, bag_start)} 〜 {format_time(range_end, bag_start)}  {count} 件")

    if wheel_samples and command_samples:
        frozen_ranges = find_frozen_wheels(wheel_samples, command_samples, minimum_frozen_seconds)
        print(f"\n== 動く指令（/cmd_vel_atom）が出ているのに /wheel_positions の値が変わらない区間  {len(frozen_ranges)} 件")
        print("   （非常停止中や、指令が小さすぎて動かないときも出る）")
        for wheel_index, range_start, range_end in frozen_ranges:
            wheel_name = CUB4_WHEEL_NAMES[wheel_index] if wheel_index < len(CUB4_WHEEL_NAMES) else f"data[{wheel_index}]"
            print(f"   {wheel_name}(data[{wheel_index}])  {format_time(range_start, bag_start)} 〜 {format_time(range_end, bag_start)}  {range_end - range_start:.3f}s")
    elif wheel_samples:
        print("\n/cmd_vel_atom が無いので、値が変わらない区間は判定できません")

    if "/mros_debug_topic" in timestamps_by_topic:
        print(f"\n== /mros_debug_topic  {len(debug_messages)} 件")
        for timestamp, text in debug_messages:
            print(f"   {format_time(timestamp, bag_start)}  {text}")


def self_test():
    regular = [index * 0.02 for index in range(100)]
    with_gap = regular[:50] + [time + 1.5 for time in regular[50:]]
    typical_interval, threshold, gaps = find_gaps(with_gap, gap_factor=5, minimum_gap_seconds=0.3)
    assert abs(typical_interval - 0.02) < 1e-9 and threshold == 0.3
    assert len(gaps) == 1 and abs((gaps[0][1] - gaps[0][0]) - 1.52) < 1e-9
    assert find_gaps(regular, 5, 0.3)[2] == []
    slow = [float(index) for index in range(10)]  # 1 Hz のトピックはしきい値が 5 秒になる
    assert find_gaps(slow, 5, 0.3)[1] == 5.0
    assert has_duplicated_wheel_value([10, 20, 10, 30])
    assert not has_duplicated_wheel_value([10, 20, 30, 40])
    assert not has_duplicated_wheel_value([10, 10])  # mcub 系の 2 要素は判定しない
    # 0.0〜2.0 秒に動く指令。左後輪だけ 0.5〜1.5 秒で値が固まる
    commands = [(index * 0.1, 0.3, 0.0) for index in range(21)]
    wheels = []
    for index in range(41):
        time = index * 0.05
        left_rear = 100 if 0.5 <= time <= 1.5 else int(time * 1000)
        wheels.append((time, [left_rear, int(time * 1000), int(time * 1000) + 1, int(time * 1000) + 2]))
    frozen = find_frozen_wheels(wheels, commands, minimum_frozen_seconds=0.5)
    assert len(frozen) == 1 and frozen[0][0] == 0, frozen
    assert abs(frozen[0][1] - 0.55) < 1e-9 and abs(frozen[0][2] - 1.55) < 1e-9, frozen
    # 指令が 0 なら止まっていて当然なので出さない
    stopped = [(index * 0.1, 0.0, 0.0) for index in range(21)]
    still = [(index * 0.05, [1, 2, 3, 4]) for index in range(41)]
    assert find_frozen_wheels(still, stopped, 0.5) == []
    assert merge_into_ranges([1.0, 1.1, 1.2, 5.0]) == [(1.0, 1.2, 3), (5.0, 5.0, 1)]
    print("self-test ok")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag_path", nargs="?")
    parser.add_argument("--gap-factor", type=float, default=5.0, help="通常周期の何倍空いたら途切れとみなすか")
    parser.add_argument("--min-gap", type=float, default=0.3, help="途切れとみなす最小の秒数")
    parser.add_argument("--min-frozen", type=float, default=0.5, help="値が変わらない区間とみなす最小の秒数")
    parser.add_argument("--self-test", action="store_true")
    arguments = parser.parse_args()
    if arguments.self_test:
        self_test()
        return
    if not arguments.bag_path:
        parser.error("bag のディレクトリを指定してください")
    report(arguments.bag_path, arguments.gap_factor, arguments.min_gap, arguments.min_frozen)


if __name__ == "__main__":
    sys.exit(main())
