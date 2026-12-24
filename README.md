# aiformula_unity
Unityシミュレーション環境

## 必要なもの
- Unity 2022.3.62f3
- ROS 2 Humble（`ros_tcp_endpoint` を含む aiformula のワークスペース）

## ワールドデータの準備
Gaussian Splat と地面メッシュは容量が大きいため git に含めていません。
[Releases (assets-v1)](https://github.com/open-rdc/aiformula_unity/releases/tag/assets-v1) から次のファイルをダウンロードしてください。

| ファイル | 中身 |
|---|---|
| `gaussian_movie1.zip` | `Assets/GaussianAssets/movie1_*.bytes`（Gaussian Splat） |
| `shihou_plane.zip` | `Assets/shihou_plane/shihou_plane.dae`, `*.png`（地面メッシュとテクスチャ） |
| `SHA256SUMS` | チェックサム |

ダウンロードしたファイルを Unity プロジェクトのフォルダ（`aiformula/`）に置いて展開します。

```bash
cd aiformula_unity/aiformula
sha256sum -c SHA256SUMS     # 任意: ダウンロードの確認
unzip gaussian_movie1.zip
unzip shihou_plane.zip
```

`.meta` はリポジトリに入っているので、展開後に Unity でプロジェクトを開けばシーン `Assets/aiformula.unity` にそのまま表示されます。

## 起動
1. ROS 2 側で Unity 用のブリッジを起動します。
   ```bash
   ros2 launch simulator unity.launch.py
   ```
2. Unity で `Assets/aiformula.unity` を開いて Play します（接続先は `127.0.0.1:10000`）。
