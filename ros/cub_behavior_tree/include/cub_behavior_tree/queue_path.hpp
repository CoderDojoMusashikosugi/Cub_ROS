// 行列区間の折れ線。queue_followerが使う幾何計算だけを置く(ROSに依存しない)。
//
// 折れ線上の位置は「始点からの道のり s [m]」で表す。
//   - ロボットの位置: locate() で今いる区間から前方だけを探して決める(後戻りしない)。
//     行列が折り返していて隣の列が近くにあっても、そちらに飛び移らないようにするため。
//   - 通路(前の人を探す範囲): 折れ線から半幅以内。始点側は最初の区間の延長まで伸ばし、
//     終点と各頂点は半円で切る(角の先にある壁などを拾わないように)。

#ifndef CUB_BEHAVIOR_TREE__QUEUE_PATH_HPP_
#define CUB_BEHAVIOR_TREE__QUEUE_PATH_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace cub_behavior_tree
{

class QueuePath
{
public:
  struct Point
  {
    double x;
    double y;
  };

  QueuePath() = default;

  // 間隔がmin_spacing未満で続く点は1つにまとめる
  explicit QueuePath(const std::vector<Point> & points, double min_spacing = 0.01)
  {
    for (const auto & p : points) {
      if (points_.empty() ||
        std::hypot(p.x - points_.back().x, p.y - points_.back().y) >= min_spacing)
      {
        points_.push_back(p);
      }
    }
    for (size_t i = 0; i + 1 < points_.size(); ++i) {
      const double dx = points_[i + 1].x - points_[i].x;
      const double dy = points_[i + 1].y - points_[i].y;
      const double len = std::hypot(dx, dy);
      seg_len_.push_back(len);
      ux_.push_back(dx / len);
      uy_.push_back(dy / len);
      cum_.push_back(cum_.back() + len);
    }
  }

  // 2点以上あるか。以下の関数はvalid()なときだけ呼ぶこと
  bool valid() const {return points_.size() >= 2;}
  double length() const {return cum_.back();}
  size_t num_segments() const {return seg_len_.size();}

  // 道のりsの点。s<0は最初の区間の延長、s>length()は最後の区間の延長上の点
  Point point_at(double s) const
  {
    const size_t n = num_segments();
    size_t j = 0;
    if (s >= length()) {
      j = n - 1;
    } else if (s > 0.0) {
      j = static_cast<size_t>(std::upper_bound(cum_.begin(), cum_.end(), s) - cum_.begin()) - 1;
      j = std::min(j, n - 1);
    }
    const double t = s - cum_[j];
    return Point{points_[j].x + ux_[j] * t, points_[j].y + uy_[j] * t};
  }

  // 位置(x, y)の道のりを返す。
  // segは今いる区間。segから、前方window[m]以内に始まる区間までの中で一番近い区間を選び、segを更新する。
  // 始点より手前・終点より先は、最初・最後の区間の延長で測る。
  double locate(double x, double y, size_t & seg, double window) const
  {
    const size_t n = num_segments();
    seg = std::min(seg, n - 1);
    double t = 0.0;
    double d = 0.0;
    project(seg, x, y, seg + 1 == n, t, d);
    const double s_ref = cum_[seg] + t;

    size_t best = seg;
    double best_d = d;
    double best_s = s_ref;
    for (size_t j = seg + 1; j < n && cum_[j] <= s_ref + window; ++j) {
      project(j, x, y, j + 1 == n, t, d);
      if (d <= best_d) {  // 同じ距離(角の外側)なら先の区間を選ぶ
        best = j;
        best_d = d;
        best_s = cum_[j] + t;
      }
    }
    seg = best;
    return best_s;
  }

  // 点(x, y)が通路(折れ線から半幅half_width以内)にあり、その道のりが[s_min, s_max]なら、
  // 道のりをsに入れてtrueを返す。角の付近で複数の区間にかかる点は、一番小さい道のりを返す。
  bool lane_position(
    double x, double y, double half_width, double s_min, double s_max, double & s) const
  {
    bool found = false;
    for (size_t j = 0; j < num_segments(); ++j) {
      // 最初の区間は手前に伸ばしているので、始まりがs_maxより先でも調べる
      if (cum_[j + 1] < s_min || (j != 0 && cum_[j] > s_max)) {
        continue;
      }
      double t = 0.0;
      double d = 0.0;
      project(j, x, y, false, t, d);
      const double sj = cum_[j] + t;
      if (d <= half_width && sj >= s_min && sj <= s_max && (!found || sj < s)) {
        s = sj;
        found = true;
      }
    }
    return found;
  }

private:
  // 区間jへの射影。tは区間の始点からの距離(区間内に収める。最初の区間は手前に、
  // extend_endなら先にも伸ばす)、dはその点までの距離
  void project(size_t j, double x, double y, bool extend_end, double & t, double & d) const
  {
    const double px = x - points_[j].x;
    const double py = y - points_[j].y;
    const double lo = j == 0 ? -std::numeric_limits<double>::infinity() : 0.0;
    const double hi = extend_end ? std::numeric_limits<double>::infinity() : seg_len_[j];
    t = std::clamp(px * ux_[j] + py * uy_[j], lo, hi);
    d = std::hypot(px - t * ux_[j], py - t * uy_[j]);
  }

  std::vector<Point> points_;
  std::vector<double> seg_len_;
  std::vector<double> ux_;
  std::vector<double> uy_;
  std::vector<double> cum_{0.0};  // 各点までの道のり
};

}  // namespace cub_behavior_tree

#endif  // CUB_BEHAVIOR_TREE__QUEUE_PATH_HPP_
