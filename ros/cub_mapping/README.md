# cub_mapping

3D点群から2D占有格子地図への変換ツールおよびナビゲーションウェイポイント編集ツールパッケージ

Cub4のGLIM GNSS統合については[ビルド・起動・座標系・検証手順](doc/glim_gnss.md)を参照してください。

動体除去については[MapCleanerのセットアップと操作手順](doc/map_cleaner.md)を参照してください。

## 概要

このパッケージは、以下の2つの主要機能を提供します：

1. **地図生成ツール**: 3D LiDAR点群データをnav2で使用可能な2D占有格子地図に変換
2. **ウェイポイント編集ツール**: ナビゲーション用のウェイポイントをRViz2上でインタラクティブに配置・編集

高低差のある環境でも、指定した高さ範囲の点群のみを抽出して2Dマップに投影することで、適切な走行可能領域を生成できます。また、生成された地図上でウェイポイントを直感的に配置し、Navigation2で使用可能なYAML形式で保存できます。

### 主な特徴

#### 地図生成ツール
- **インタラクティブな領域選択**: RViz2上でマウスとキーボードを使って直感的に領域を指定
- **リアルタイム可視化**: 選択領域と2D地図をリアルタイムで確認
- **動的な高さ調整**: スクロール操作で2D地図の表示高さを自由に変更可能
- **自動マップサイズ調整**: 点群の範囲に応じて自動的に地図サイズを設定
- **nav2互換**: 生成された地図はnav2でそのまま使用可能

#### ウェイポイント編集ツール
- **視覚的な配置**: RViz2上でマウスクリックによりウェイポイントを配置
- **方向調整**: スクロールホイールでウェイポイントの向き(yaw)を調整
- **プレビュー表示**: 配置前に矢印でウェイポイントの位置と向きを確認
- **複数グループ対応**: ウェイポイントをグループごとに管理
- **2D/3D地図表示**: 2Dマップと3D点群を同時表示して位置合わせ
- **YAMLフォーマット**: cub_behavior_tree互換のYAML形式で保存

## アーキテクチャ

### システム構成

```
┌─────────────────┐
│  PCDファイル    │
└────────┬────────┘
         │
         ▼
┌─────────────────────────────────────┐
│  pcd_to_pointcloud                   │
│  (PCL ROS)                           │
└──────────┬──────────────────────────┘
           │ /cloud_pcd (PointCloud2)
           ▼
┌─────────────────────────────────────┐
│  MapConverterNode                    │
│  (バックエンド)                      │
│  - 点群受信・保存                    │
│  - 領域抽出・2D投影                  │
│  - OccupancyGrid生成                 │
│  - map_slice TFブロードキャスト      │
└──┬──────────┬─────────┬─────────────┘
   │          │         │
   │          │         └─> TF: map → map_slice
   │          │
   │          └─> /occupancy_grid (OccupancyGrid)
   │
   └──> Services: /add_region, /save_map, /clear_map
        Topics: /map_slice_height (購読)

┌─────────────────────────────────────┐
│  RViz2                               │
│  + PointCloudTo2DTool               │
│  (フロントエンド)                    │
│  - インタラクティブUI                │
│  - 高さ情報送信                      │
│  - 領域可視化                        │
└──────────────────────────────────────┘
           │
           └─> /map_slice_height (Float64)
```

### TFフレーム階層

```
map (固定フレーム)
 └─ map_slice (動的フレーム, z軸方向に移動可能)
     └─ OccupancyGrid (2D地図)
```

**重要**: `map_slice`フレームはツールのスクロール操作に応じて高さが変化し、2D地図がその高さで表示されます。これにより、多層階の環境でも各階の地図を確認できます。

## 機能

### 1. RViz2 ツールプラグイン: PointCloudTo2DTool

インタラクティブに点群の領域を選択し、バックエンドノードに送信するツールです。

#### 操作方法

1. **ツールの起動**: RViz2のツールバーから「PointCloudTo2DTool」を選択、または`z`キーを押す

2. **領域の指定**:
   - **マウス移動**: XY平面上の位置を指定
   - **マウススクロール**: 2D地図の高さ（Z方向）を調整
   - **Shift + スクロール**: 領域の幅を調整
   - **Ctrl + スクロール**: 高さ方向の範囲を調整
   - **左クリック**: 現在の設定で領域を確定してバックエンドに送信

3. **可視化**:
   - 黄色の垂直線: カーソル位置（XY）
   - 緑色の半透明ボックス: 選択領域のワイヤフレーム（底面が地図の高さ）

#### ツールプロパティ

RViz2の「Tool Properties」パネルで以下のパラメータを調整できます：

- **Height (Z)**: map_sliceフレームの高さ（m）
  - デフォルト: 0.0
  - 範囲: -10.0 ～ 10.0

- **Width**: XY平面での領域の幅（m）
  - デフォルト: 2.0
  - 範囲: 0.5 ～ 20.0

- **Height Range**: Z方向の抽出範囲（m）
  - デフォルト: 1.0
  - 範囲: 0.1 ～ 5.0
  - 注: 範囲はmap_slice平面から上方向

- **Wireframe Color**: ワイヤフレームの色
  - デフォルト: 緑 (RGB: 0, 255, 0)

- **Auto Send**: マウス移動時に自動で領域を送信
  - デフォルト: false

### 2. バックエンドノード: MapConverterNode

点群データを処理し、2D占有格子地図を生成するノードです。

#### 主要機能

1. **点群の受信と保存**
   - `/cloud_pcd` トピックから点群を受信
   - 全点群をメモリに保持

2. **自動マップサイズ設定**
   - 初回の点群受信時に、点群のバウンディングボックスを計算
   - 10%のマージンを追加してマップサイズを自動設定
   - 原点も点群の中心に合わせて調整

3. **領域抽出と2D投影**
   - 指定された3D領域内の点群を抽出（PCL CropBox使用）
   - Z座標を無視してXY平面に投影
   - 占有格子セルを更新（占有=100, 未知=-1）

4. **TFブロードキャスト**
   - `map` → `map_slice` 変換を10Hzでブロードキャスト
   - ツールから受信した高さ情報に基づいてTFを更新

5. **地図の保存**
   - PGM形式の画像ファイル
   - YAMLメタデータファイル（nav2互換）
   - タイムスタンプ付きディレクトリに保存

## ビルド

```bash
# コンテナ内でビルド
./docker/run_in_container.sh cbs cub_mapping
```

## 使用例

### クイックスタート（Launchファイルを使用）

すべてを一度に起動：

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 launch cub_mapping mapping_tool.launch.py"
```

パラメータをカスタマイズ：

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 launch cub_mapping mapping_tool.launch.py \
  params_file:=/path/to/custom_params.yaml \
  pcd_file:=/path/to/pointcloud.pcd"
```

### 個別起動

#### 1. バックエンドノードの起動

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 run cub_mapping map_converter_node \
  --ros-args --params-file ~/colcon_ws/install/cub_mapping/share/cub_mapping/params/map_converter.yaml"
```

または、パラメータを直接指定：

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 run cub_mapping map_converter_node \
  --ros-args -p resolution:=0.05 -p map_frame:=map"
```

#### 2. 点群データの読み込み

```bash
# PCDファイルから点群をパブリッシュ
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 run pcl_ros pcd_to_pointcloud \
  --ros-args -p file_name:=/path/to/pointcloud.pcd -p tf_frame:=map"
```

#### 3. RViz2の起動

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 run rviz2 rviz2 \
  -d ~/colcon_ws/install/cub_mapping/share/cub_mapping/rviz/map_converter.rviz"
```

#### 4. RViz2でツールを使用

1. RViz2のツールバーから「PointCloudTo2DTool」を選択、または`z`キーを押す
2. マウスとキーボードで領域を指定：
   - マウス移動: XY位置
   - スクロール: 地図の高さ
   - Shift+スクロール: 幅
   - Ctrl+スクロール: 高さ範囲
3. 左クリックで領域を追加
4. 必要に応じて`/save_map`サービスで地図を保存

## パラメータ設定

### map_converter.yaml

```yaml
map_converter_node:
  ros__parameters:
    # 地図の解像度（m/セル）
    resolution: 0.2

    # 地図サイズ（m）※点群受信後に自動設定されるため通常は変更不要
    map_width: 50.0
    map_height: 50.0

    # 地図原点（m）※点群受信後に自動設定されるため通常は変更不要
    origin_x: -25.0
    origin_y: -25.0

    # 固定フレームID
    map_frame: "map"

    # 購読する点群トピック
    pointcloud_topic: "/cloud_pcd"

    # 地図保存先ディレクトリ
    output_directory: "/home/cub/maps"

    # OccupancyGridのパブリッシュ周期（Hz）
    publish_rate: 1.0

    # map_sliceフレームの初期高さ（m）
    slice_height: 0.0

    # TFブロードキャスト周期（Hz）
    tf_publish_rate: 10.0
```

## サービスインターフェース

### AddRegion.srv

領域追加リクエスト:
```
float64 center_x        # 領域中心のX座標（m）
float64 center_y        # 領域中心のY座標（m）
float64 center_z        # 領域中心の高さ（m）
float64 width           # XY平面での幅（m）
float64 height_range    # Z方向の範囲（m）
---
bool success            # 処理成功フラグ
string message          # ステータスメッセージ
int32 points_processed  # 処理した点の数
```

## 提供サービス

### map_converter_node

- **`/add_region`** (`cub_mapping/srv/AddRegion`)
  - 指定された領域の点群を2Dマップに追加
  - RViz2ツールから自動的に呼び出されます

- **`/save_map`** (`std_srvs/srv/Trigger`)
  - 現在の地図をPGM+YAML形式で保存
  - タイムスタンプ付きディレクトリに保存

  ```bash
  ./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
    ros2 service call /save_map std_srvs/srv/Trigger"
  ```

- **`/clear_map`** (`std_srvs/srv/Trigger`)
  - 地図をクリア（すべてのセルを未知状態に戻す）

  ```bash
  ./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
    ros2 service call /clear_map std_srvs/srv/Trigger"
  ```

## パブリッシュされるトピック

### map_converter_node

- **`/occupancy_grid`** (`nav_msgs/msg/OccupancyGrid`)
  - 生成された2D占有格子地図（nav2互換）
  - フレームID: `map_slice`
  - パブリッシュ周期: 1.0 Hz（デフォルト）

- **`/region_markers`** (`visualization_msgs/msg/Marker`)
  - RViz2で処理済み領域を可視化するマーカー
  - フレームID: `map`

## 購読されるトピック

### map_converter_node

- **`/cloud_pcd`** (`sensor_msgs/msg/PointCloud2`)
  - 入力点群データ
  - 初回受信時に地図サイズを自動設定

- **`/map_slice_height`** (`std_msgs/msg/Float64`)
  - map_sliceフレームの高さ情報
  - PointCloudTo2DTool から送信される

## TF (Transform Frames)

### ブロードキャスト

- **`map` → `map_slice`**
  - 親フレーム: `map`
  - 子フレーム: `map_slice`
  - ブロードキャスト周期: 10.0 Hz
  - Z軸方向のオフセット: `slice_height` パラメータ値
  - 用途: 2D地図の表示高さを動的に変更

---

# テライン解析ツール（TerrainAnalysis）

## 概要

TerrainAnalysisノードは、PCDファイルから読み込んだ3D点群データを解析し、地面高さを推定して障害物を自動検出する2D OccupancyGridを生成します。map_converter_nodeの手動領域選択とは異なり、点群全体を自動的に処理して障害物マップを生成します。

### 主な特徴

- **自動地面検出**: 分位点法により各セルの地面高さを自動推定
- **障害物検出**: 地面からの相対高さで障害物を判定
- **点群分類**: 地面点群と障害物点群を分離して可視化
- **Nav2互換**: 生成されたマップはnav2でそのまま使用可能

## システム構成

```
┌─────────────────┐
│  PCDファイル    │
└────────┬────────┘
         │
         ▼
┌─────────────────────────────────────┐
│  pcd_to_pointcloud                   │
│  (PCL ROS)                           │
└──────────┬──────────────────────────┘
           │ /cloud_pcd (PointCloud2)
           ▼
┌─────────────────────────────────────┐
│  TerrainAnalysisNode                 │
│  - 点群受信                          │
│  - 地面高さ推定                      │
│  - 障害物検出                        │
│  - OccupancyGrid生成                 │
└──┬──────────┬─────────┬─────────────┘
   │          │         │
   │          │         └─> /obstacle_cloud (PointCloud2)
   │          │
   │          └─> /ground_cloud (PointCloud2)
   │
   └──> /terrain_occupancy_grid (OccupancyGrid)

Services: /generate_terrain_map, /save_terrain_map
```

## クイックスタート

### 1. Launchファイルを使用して起動

```bash
ros2 launch cub_mapping terrain_analysis.launch.py
```

### 2. 点群データの読み込み

```bash
ros2 run pcl_ros pcd_to_pointcloud \
  --ros-args -p file_name:=/path/to/pointcloud.pcd -p tf_frame:=map
```

### 3. マップの生成と保存

```bash
# マップ生成（auto_generate:=trueの場合は自動実行）
ros2 service call /generate_terrain_map std_srvs/srv/Trigger {}

# マップ保存
ros2 service call /save_terrain_map std_srvs/srv/Trigger {}
```

## パラメータ設定

### terrain_analysis.yaml

```yaml
terrain_analysis_node:
  ros__parameters:
    # グリッド解像度（m/セル）
    resolution: 0.2

    # 障害物検出の高さ閾値（地面からの相対高さ）
    obstacle_height_min: 0.15  # この高さ以上が障害物（m）
    obstacle_height_max: 2.0   # この高さ以下が障害物（m）
    ground_clearance: 0.1      # 地面判定の許容誤差（m）

    # 地面推定パラメータ
    quantile_z: 0.25           # 地面推定の分位点（0.0-1.0）
    min_points_per_cell: 3     # セルの状態判定に必要な最小点数

    # フレーム・トピック設定
    map_frame: "map"
    pointcloud_topic: "/cloud_pcd"

    # 出力設定
    output_directory: "/path/to/maps"
    auto_generate: true        # 点群受信時に自動でマップ生成
```

### パラメータの詳細

| パラメータ | 型 | デフォルト | 説明 |
|-----------|---|----------|------|
| `resolution` | double | 0.2 | グリッド解像度（m/セル） |
| `obstacle_height_min` | double | 0.15 | 障害物判定の最小高さ（m） |
| `obstacle_height_max` | double | 2.0 | 障害物判定の最大高さ（m） |
| `ground_clearance` | double | 0.1 | 地面判定の許容誤差（m） |
| `quantile_z` | double | 0.25 | 地面推定の分位点。小さいほど保守的 |
| `min_points_per_cell` | int | 3 | セル判定に必要な最小点数 |
| `map_frame` | string | "map" | 固定フレームID |
| `pointcloud_topic` | string | "/cloud_pcd" | 購読する点群トピック |
| `output_directory` | string | "/tmp/terrain_maps" | 地図保存先ディレクトリ |
| `auto_generate` | bool | true | 点群受信時に自動でマップ生成 |
| `enable_slope_filter` | bool | true | 勾配制約付き領域拡張フィルタの有効化 |
| `max_ground_slope` | double | 0.5 | 地面として許容する最大勾配（tan(θ)） |
| `max_ground_jump` | double | 0.3 | 隣接セル間の最大許容段差（m） |
| `min_ground_cluster_size` | int | 100 | 地面とみなす最小クラスタサイズ（セル数） |
| `fill_iterations` | int | 5 | 地面高さの欠損補間（穴埋め）の反復回数 |

## 提供サービス

### terrain_analysis_node

- **`/generate_terrain_map`** (`std_srvs/srv/Trigger`)
  - 現在の点群データからテラインマップを生成
  - `auto_generate: true` の場合は点群受信時に自動実行

  ```bash
  ros2 service call /generate_terrain_map std_srvs/srv/Trigger {}
  ```

- **`/save_terrain_map`** (`std_srvs/srv/Trigger`)
  - 生成されたマップをPGM+YAML形式で保存
  - タイムスタンプ付きディレクトリ（`terrain_YYYYMMDD_HHMMSS`）に保存

  ```bash
  ros2 service call /save_terrain_map std_srvs/srv/Trigger {}
  ```

## パブリッシュされるトピック

### terrain_analysis_node

- **`/terrain_occupancy_grid`** (`nav_msgs/msg/OccupancyGrid`)
  - 生成された2D障害物マップ（nav2互換）
  - 値: 0=自由, 100=障害物, -1=未知
  - パブリッシュ周期: 1.0 Hz

- **`/ground_cloud`** (`sensor_msgs/msg/PointCloud2`)
  - 地面と判定された点群
  - RViz2で緑色で表示すると地面を確認可能

- **`/obstacle_cloud`** (`sensor_msgs/msg/PointCloud2`)
  - 障害物と判定された点群
  - RViz2で赤色で表示すると障害物を確認可能

## 購読されるトピック

### terrain_analysis_node

- **`/cloud_pcd`** (`sensor_msgs/msg/PointCloud2`)
  - 入力点群データ
  - `auto_generate: true` の場合、受信時に自動でマップ生成

## 障害物検出アルゴリズム

1. **点群のグリッド分割**: 点群をXY平面のセルに分割
2. **高さ情報の収集**: 各セル内の全点のZ座標を収集
3. **初期地面高さの推定**: 分位点法（デフォルト25%）で各セルの地面高さを暫定推定
4. **勾配制約付き領域拡張（外れ値・枝の除去）**: 8近傍BFSで連続した地面クラスタを特定し、地面から孤立した空中物（木の枝や屋根）を地面候補から除外
5. **反復補間**: 枝を除去した穴や点の少ないセルを周囲の健全な地面から滑らかに反復補間
6. **障害物判定**: 正しい地面からの相対高さが `obstacle_height_min` ～ `obstacle_height_max` の範囲にある点を障害物として判定
7. **OccupancyGrid生成**: 障害物が存在するセルを占有（100）、それ以外を自由（0）としてマーク

## 使用例

### map_converter_nodeとの併用

`map_converter_node`で手動領域選択を行い、`terrain_analysis_node`で自動障害物検出を行うことで、より正確なマップを作成できます。

```bash
# 両方のノードを起動
ros2 launch cub_mapping mapping_tool.launch.py &
ros2 launch cub_mapping terrain_analysis.launch.py

# terrain_analysisの結果を確認
ros2 topic echo /terrain_occupancy_grid --once
```

### RViz2での可視化

### 手動地図修正用 Intensity 重ね合わせ画像の生成

生成した 2D 地図（PGM）を手動で編集する際、白線やマンホール、舗装境界を識別しやすくするために、**PCD 点群の反射強度（Intensity）を 2D 地図と完全に同一サイズ・解像度で射影した透過カラー画像（RGBA PNG）** を生成できます。
既定の点群には動体除去済みの `maps/mid360_cleaned/clean_map.pcd` が使用されます。

```bash
# 基本実行（--pcd 省略時は clean_map.pcd を自動使用）
ros2 run cub_mapping pcd_to_intensity_image --yaml /home/cub/maps/terrain_analysis_output/1017_02/map.yaml
```

- **主なオプション**:
  - `--pcd <path>`: 入力PCD（デフォルト: `/home/cub/maps/mid360_cleaned/clean_map.pcd`）
  - `--yaml <path>`: 対象の 2D 地図の `map.yaml`（必須）
  - `--colormap <name>`: `turbo` (デフォルト), `viridis`, `jet`, `gray`
  - `--min_z <val>`, `--max_z <val>`: Z方向の高さ制限（例: 地面付近だけに限定する場合）
  - `--percentile_clip <val>`: 高反射ノイズを除去する上限パーセンタイル（デフォルト: 99.0%）
  - `--output, -o <path>`: 出力画像パス（デフォルト: `map.yaml` と同じディレクトリに `map_intensity.png`）

GIMP や画像編集ツールで下レイヤーに `map.pgm`、上レイヤーに `map_intensity.png`（不透明度 50% など）を重ねることで、白線や縁石の位置を確認しながら正確に地図を修正できます。

RViz2で以下のディスプレイを追加すると、結果を確認できます：

1. **Map** (`/terrain_occupancy_grid`): 障害物マップ
2. **PointCloud2** (`/ground_cloud`): 地面点群（緑色推奨）
3. **PointCloud2** (`/obstacle_cloud`): 障害物点群（赤色推奨）

---

# ウェイポイント編集ツール

## 概要

Waypoint Editor Toolは、Navigation2で使用するウェイポイント（経由点）をRViz2上でインタラクティブに作成・編集するためのツールです。2Dマップと3D点群を参照しながら、直感的にウェイポイントを配置できます。

## システム構成

```
┌─────────────────┐         ┌─────────────────┐
│  2D Map (YAML)  │         │  3D PCD File    │
└────────┬────────┘         └────────┬────────┘
         │                           │
         ▼                           ▼
┌─────────────────┐         ┌─────────────────┐
│  map_server     │         │ pcd_to_         │
│  (Nav2)         │         │ pointcloud      │
└────────┬────────┘         └────────┬────────┘
         │                           │
         │ /map                      │ /cloud_pcd_waypoint
         │                           │
         └───────────┬───────────────┘
                     │
                     ▼
         ┌───────────────────────────┐
         │  RViz2                     │
         │  + WaypointEditTool        │
         │  (フロントエンド)          │
         │  - プレビュー矢印          │
         │  - マウス/キーボード操作   │
         └───────────┬───────────────┘
                     │ Services
                     ▼
         ┌───────────────────────────┐
         │  waypoint_manager_node    │
         │  (バックエンド)            │
         │  - ウェイポイント管理      │
         │  - YAML I/O               │
         │  - マーカー可視化          │
         └───────────────────────────┘
```

## クイックスタート

### 1. ツールの起動

```bash
# 既存のウェイポイントファイルを読み込んで起動
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 launch cub_mapping waypoint_editor.launch.py"
```

デフォルトでは以下のファイルが読み込まれます:
- ウェイポイント: `/home/cub/colcon_ws/src/cub/cub_behavior_tree/routes/3d_waypoints.yaml`
- 2Dマップ: `/home/cub/maps/20251126_123706/map.yaml`
- 3D点群: `/home/cub/maps/map_tc25_gnss_0_3.pcd`

カスタムファイルを指定する場合:

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 launch cub_mapping waypoint_editor.launch.py \
  waypoint_file:=/home/cub/colcon_ws/src/cub/cub_behavior_tree/routes/kakunin.yaml \
  map_file:=/home/cub/maps/1017_02/map.yaml \
  pcd_file:=/home/cub/maps/1017_02/1017_velodyne.pcd"
```

### 2. RViz2でウェイポイントを配置

#### 基本操作

1. **ツールを有効化**: RViz2のツールバーから「WaypointEditTool」を選択、または `w` キーを押す
   - 追加・挿入先のグループは「Waypoint Editor パネル」で選択します（[後述](#3-waypoint-editor-パネル)）

2. **マウスで編集**（モード切り替えは不要です）:

   | 操作 | 動作 |
   |------|------|
   | マウス移動 | カーソル位置にプレビュー矢印（シアン）を表示。既存ウェイポイントの上（0.5m以内）では、そのウェイポイントがハイライト（オレンジ）されます |
   | マウススクロール | 次に追加するウェイポイントの向き(yaw角)を調整 |
   | 何もない場所を左クリック | パネルで選択中のグループの末尾にウェイポイントを追加 |
   | Shift + 左クリック | カーソルに最も近い既存ウェイポイントの直後に挿入（途中への追加） |
   | 既存ウェイポイントを左ドラッグ | 離した位置へ移動（向きと順番は変わりません） |
   | ドラッグ中に右クリック | 移動をキャンセル |
   | 既存ウェイポイントを右クリック | 削除（後続の番号は1つずつ詰められます） |

   - Shift + 左クリックの挿入対象は選択中のグループ内でカーソルから5m以内のウェイポイントです。条件に合うものがない場合は末尾に追加されます
   - 既存ウェイポイントを左クリックしただけ（ほぼ動かさずに離した）の場合は何も起きません

3. **配置されたウェイポイント**: RViz2上に矢印マーカーとして表示されます。矢印の上の数字はグループ内の番号です

#### キーボード操作について

このツールは `w`（ツールの有効化/無効化）以外のキーを使いません。RViz2では他ツールのショートカットキーが優先されるためです（`m` = Move Camera、`s` = Select、`i` = Interact、`c` = Focus Camera、`n` = Measure、`p` = 2D Pose Estimate、`g` = 2D Goal Pose、`u` = Publish Point）。また、`Esc` を押すとデフォルトツール（Interact）に戻ります。

#### Tool Properties パネル

RViz2の「Tool Properties」パネルで以下を調整できます:

- **Default Yaw**: デフォルトの向き角度（-π ～ π rad）
- **Preview Color**: プレビュー矢印の色（デフォルト: シアン）
- **Highlight Color**: 既存ウェイポイントをハイライト・ドラッグ中の矢印の色（デフォルト: オレンジ）
- **Arrow Scale**: 矢印のサイズ（0.1 ～ 2.0）

### 3. Waypoint Editor パネル

グループの管理とファイルの保存・読み込みは、RViz2の「WaypointEditorPanel」から行います（CLIでのサービス呼び出しは不要です）。`waypoint_editor.rviz` では最初から表示されています。表示されていない場合は、メニューの「Panels」→「Add New Panel」→「cub_mapping/WaypointEditorPanel」で追加してください。

```
┌ WaypointEditorPanel ─────────────────────────┐
│ File: furo_waypoints.yaml  [unsaved changes] │
│ [Save] [Load...]                             │
├──────────────────────────────────────────────┤
│   │ Group               │ WPs │ Require Input │
│ 0 │ first corner        │  3  │      □        │ ← 選択中 = 追加先
│ 1 │ city hall right top │  8  │      ☑        │
├──────────────────────────────────────────────┤
│ [New Group] [Rename] [Delete]                │
│ (ステータスメッセージ)                        │
└──────────────────────────────────────────────┘
```

| 操作 | 動作 |
|------|------|
| 行を選択 | そのグループを WaypointEditTool の追加・挿入先にする |
| **New Group** | 名前を入力してグループを作成（作成したグループが選択されます） |
| 名前をダブルクリック / **Rename** | グループ名をその場で編集（Enterで確定、Escで取り消し） |
| **Delete** | 確認ダイアログの後、選択中のグループとそのウェイポイントを削除 |
| **Require Input** のチェック | グループの `require_input` を切り替え |
| **Save** | 現在のファイル（File欄）に上書き保存 |
| **Load...** | ファイルダイアログでYAMLを選んで読み込み（未保存の変更がある場合は確認あり） |

- 行番号はグループのインデックス（0始まり）です
- 一覧は1秒ごとにバックエンドから更新されます。CLIなど外部から変更した内容も反映されます
- 未保存の変更があると File 欄に `[unsaved changes]` と表示されます。`auto_save: false`（デフォルト）の場合は自動保存されないので、終了前に Save してください
- ファイルダイアログに表示されるのはコンテナ内のパスです（`/home/cub/colcon_ws/src/cub/` がホストの `ros/` に対応）
- コンテナに日本語フォントがない環境を考慮し、パネルの表示は英語です。グループ名も英数字を推奨します

## ウェイポイント形式

### YAML フォーマット

cub_behavior_tree互換のYAML形式を使用します:

```yaml
waypoint_groups:
  - group_name: "Start Path"
    require_input: false
    waypoints:
      - x: 36.507
        y: 3.542
        yaw: 1.530
      - x: 37.123
        y: 4.678
        yaw: 0.785

  - group_name: "Return Path"
    require_input: true
    waypoints:
      - x: 38.456
        y: 5.234
        yaw: -1.570
```

### フィールド説明

- `waypoint_groups`: ウェイポイントグループのリスト
  - `group_name`: グループの名前（文字列）
  - `require_input`: ユーザー入力が必要かどうか（真偽値）
  - `queue`: 行列区間かどうか（真偽値、省略時 false）。true のとき、最初の waypoint までは Nav2 で行き、そこから全 waypoint をつないだ折れ線を `queue_follower` で前の物体の後ろに並びながら走る。2点以上必要
  - `waypoints`: ウェイポイントのリスト
    - `x`: X座標（m、mapフレーム基準）
    - `y`: Y座標（m、mapフレーム基準）
    - `yaw`: 向き角度（rad、-π ～ π）

## サービスインターフェース

### waypoint_manager_node 提供サービス

#### ウェイポイント操作

- **`/add_waypoint`** (`cub_mapping/srv/AddWaypoint`)
  ```
  int32 group_index
  float64 x
  float64 y
  float64 yaw
  ---
  bool success
  string message
  int32 waypoint_index
  ```
  指定グループにウェイポイントを追加

- **`/delete_waypoint`** (`cub_mapping/srv/DeleteWaypoint`)
  ```
  int32 group_index
  int32 waypoint_index
  ---
  bool success
  string message
  ```
  ウェイポイントを削除

- **`/move_waypoint`** (`cub_mapping/srv/MoveWaypoint`)
  ```
  int32 group_index
  int32 waypoint_index
  float64 new_x
  float64 new_y
  ---
  bool success
  string message
  ```
  ウェイポイントの位置を変更

- **`/update_waypoint_yaw`** (`cub_mapping/srv/UpdateWaypointYaw`)
  ```
  int32 group_index
  int32 waypoint_index
  float64 new_yaw
  ---
  bool success
  string message
  ```
  ウェイポイントの向きを変更

- **`/insert_waypoint`** (`cub_mapping/srv/InsertWaypoint`)
  ```
  int32 group_index
  int32 insert_index
  float64 x
  float64 y
  float64 yaw
  ---
  bool success
  string message
  ```
  指定位置にウェイポイントを挿入

#### グループ操作

- **`/create_group`** (`cub_mapping/srv/CreateGroup`)
  ```
  string group_name
  bool require_input
  ---
  bool success
  string message
  int32 group_index
  ```
  新しいグループを作成

- **`/delete_group`** (`cub_mapping/srv/DeleteGroup`)
  ```
  int32 group_index
  ---
  bool success
  string message
  ```
  グループを削除

- **`/rename_group`** (`cub_mapping/srv/RenameGroup`)
  ```
  int32 group_index
  string new_name
  ---
  bool success
  string message
  ```
  グループ名を変更

- **`/set_require_input`** (`cub_mapping/srv/SetRequireInput`)
  ```
  int32 group_index
  bool require_input
  ---
  bool success
  string message
  ```
  グループのrequire_inputフラグを設定

#### ファイル操作

- **`/load_waypoints`** (`cub_mapping/srv/LoadWaypoints`)
  ```
  string filepath
  ---
  bool success
  string message
  int32 num_groups
  ```
  YAMLファイルからウェイポイントを読み込み

## CLI操作例

### グループの作成

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 service call /create_group cub_mapping/srv/CreateGroup \
  '{group_name: \"shiyakusyo\", require_input: false}'"
```

### ウェイポイントの追加

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 service call /add_waypoint cub_mapping/srv/AddWaypoint \
  '{group_index: 0, x: 10.0, y: 20.0, yaw: 1.57}'"
```

### ウェイポイントの削除

```bash
./docker/run_in_container.sh "source ~/colcon_ws/install/setup.bash && \
  ros2 service call /delete_waypoint cub_mapping/srv/DeleteWaypoint \
  '{group_index: 0, waypoint_index: 2}'"
```

## パラメータ設定

### waypoint_editor.yaml

```yaml
waypoint_manager_node:
  ros__parameters:
    # 可視化のフレームID
    frame_id: "map"

    # 自動ロードするウェイポイントファイル（空 = ロードしない）
    waypoint_file: ""

    # マーカー配信周期（Hz）
    publish_rate: 10.0

    # 変更時に自動保存
    auto_save: false

    # 可視化設定
    show_waypoint_numbers: true  # ウェイポイント番号を表示
    show_connections: true       # ウェイポイント間の線を表示
```

## パブリッシュされるトピック

- **`/waypoint_editor/current_group`** (`std_msgs/msg/Int32`, transient local)
  - Waypoint Editor パネルが配信する、追加・挿入先のグループインデックス
  - WaypointEditTool が購読します

- **`/waypoint_markers`** (`visualization_msgs/msg/MarkerArray`)
  - ウェイポイントの可視化マーカー
  - グループごとに異なる色（虹色）で表示
  - 矢印マーカー（位置と向き）
  - テキストマーカー（ウェイポイント番号）
  - ラインマーカー（ウェイポイント間の接続線）

## トラブルシューティング

### ウェイポイントが配置できない

1. **ツールが有効化されているか確認**:
   - RViz2のツールバーで「WaypointEditTool」が選択されているか確認
   - または `w` キーを押してツールを有効化

2. **サービスが利用可能か確認**:
   ```bash
   ros2 service list | grep add_waypoint
   ```

3. **バックエンドノードが起動しているか確認**:
   ```bash
   ros2 node list | grep waypoint_manager
   ```

### マーカーが表示されない

1. **トピックが配信されているか確認**:
   ```bash
   ros2 topic echo /waypoint_markers --once
   ```

2. **RViz2でトピックが購読されているか確認**:
   - Displaysパネルで「Waypoint Markers」が有効になっているか
   - トピック名が `/waypoint_markers` になっているか

### プレビュー矢印が表示されない

1. **ツールが有効化されているか確認**
2. **カメラがmap平面を見ているか確認**: 地面（Z=0）との交差判定が必要

## 将来の機能拡張

Phase 3以降で以下の機能を実装予定:

- [x] **ウェイポイントの移動**: 既存ウェイポイントを左ドラッグ
- [x] **グループ管理パネル**: Waypoint Editor パネル
- [ ] **向きの変更**: 既存ウェイポイントのyawを変更（バックエンドの `/update_waypoint_yaw` は実装済み）
- [ ] **Undo/Redo**: 操作の取り消し・やり直し
- [ ] **Copy/Paste**: ウェイポイントのコピー＆ペースト
- [ ] **Multi-selection**: 複数ウェイポイントの同時選択・移動

---

# 地図生成ツール（既存機能）

## ディレクトリ構成

```
cub_mapping/
├── CMakeLists.txt                     # ビルド設定
├── package.xml                        # パッケージメタデータ
├── README.md                          # このファイル
├── include/cub_mapping/
│   ├── pointcloud_to_2d_tool.hpp      # 地図生成ツールヘッダー
│   ├── map_converter_node.hpp         # 地図生成バックエンドヘッダー
│   ├── waypoint_edit_tool.hpp         # ウェイポイント編集ツールヘッダー
│   ├── waypoint_manager_node.hpp      # ウェイポイント管理バックエンドヘッダー
│   └── waypoint_types.hpp             # ウェイポイントデータ構造定義
├── src/
│   ├── pointcloud_to_2d_tool.cpp      # 地図生成ツール実装
│   ├── map_converter_node.cpp         # 地図生成バックエンド実装
│   ├── waypoint_edit_tool.cpp         # ウェイポイント編集ツール実装
│   └── waypoint_manager_node.cpp      # ウェイポイント管理バックエンド実装
├── srv/
│   ├── AddRegion.srv                  # 地図生成用サービス
│   ├── AddWaypoint.srv                # ウェイポイント追加
│   ├── DeleteWaypoint.srv             # ウェイポイント削除
│   ├── MoveWaypoint.srv               # ウェイポイント移動
│   ├── UpdateWaypointYaw.srv          # ウェイポイント方向更新
│   ├── InsertWaypoint.srv             # ウェイポイント挿入
│   ├── CreateGroup.srv                # グループ作成
│   ├── DeleteGroup.srv                # グループ削除
│   ├── RenameGroup.srv                # グループ名変更
│   ├── SetRequireInput.srv            # require_inputフラグ設定
│   └── LoadWaypoints.srv              # ウェイポイント読み込み
├── launch/
│   ├── mapping_tool.launch.py         # 地図生成ツール起動
│   └── waypoint_editor.launch.py      # ウェイポイント編集ツール起動
├── params/
│   ├── map_converter.yaml             # 地図生成パラメータ
│   └── waypoint_editor.yaml           # ウェイポイント編集パラメータ
├── rviz/
│   ├── map_converter.rviz             # 地図生成用RViz設定
│   └── waypoint_editor.rviz           # ウェイポイント編集用RViz設定
└── plugins_description.xml            # RVizプラグイン登録
```

## 実装詳細

### バックエンド主導のTF管理

このパッケージでは、TF（Transform Frame）の管理をバックエンドノード（MapConverterNode）に集約する設計を採用しています。

**メリット:**
- ツール非起動時でも2D地図が表示される
- 責任の明確な分離（バックエンド=TF管理、フロントエンド=UI操作）
- ツール再起動時も地図の高さが維持される

**通信フロー:**
1. ユーザーがRViz2ツールでスクロール操作
2. ツールが`/map_slice_height`トピックに高さ情報をパブリッシュ
3. バックエンドノードが高さ情報を受信して`map_slice` TFを更新
4. RViz2が更新されたTFに基づいて2D地図を描画

### 領域抽出アルゴリズム

1. **領域定義**: ユーザーが指定した中心座標(x, y, z)、幅(w)、高さ範囲(h)
2. **CropBox適用**: PCLのCropBoxフィルタで3D領域内の点群を抽出
   - X範囲: [x - w/2, x + w/2]
   - Y範囲: [y - w/2, y + w/2]
   - Z範囲: [z - h/2, z + h/2]
3. **2D投影**: 抽出された点のZ座標を無視してXY平面に投影
4. **グリッド更新**: 対応する占有格子セルを「占有」(100)に設定

### 地図の保存形式

保存される地図は以下の構成：

```
/home/cub/maps/YYYYMMDD_HHMMSS/
├── map.pgm      # 画像ファイル（8bit グレースケール）
└── map.yaml     # メタデータファイル
```

**map.yaml の内容:**
```yaml
image: map.pgm
resolution: 0.2           # m/セル
origin: [-25.0, -25.0, 0.0]  # [x, y, θ]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

## トラブルシューティング

### 地図が表示されない

1. **点群が受信されているか確認:**
   ```bash
   ros2 topic echo /cloud_pcd --once
   ```

2. **TFフレームが存在するか確認:**
   ```bash
   ros2 run tf2_ros tf2_echo map map_slice
   ```

3. **OccupancyGridがパブリッシュされているか確認:**
   ```bash
   ros2 topic echo /occupancy_grid --once
   ```

### ツールが反応しない

1. **ツールが起動されているか確認** (RViz2のツールバーで確認)
2. **サービスが利用可能か確認:**
   ```bash
   ros2 service list | grep add_region
   ```

### 地図が空のまま

1. **領域を追加しているか確認** (左クリックで領域を追加)
2. **指定した高さに点群が存在するか確認** (RViz2で3D点群を確認)

## 依存関係

- ROS2 Humble
- RViz2
- PCL (Point Cloud Library) 1.12+
- PCL ROS 2.4+
- Ogre3D (RViz2の依存)
- Qt5
- OpenCV 4.5+
- TF2

## ライセンス

Apache-2.0
