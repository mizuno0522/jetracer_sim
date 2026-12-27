# 立体の会場 (venue)

車載カメラに写るコースと会場を、写真と図面から作った立体で描く。使うかどうかは起動のときに選ぶ。指定しなければ、これまでと同じ CG になる。

- **コース** (板 39 枚・床・テープ・人工芝・滑り板・坂道・でこぼこ道・暗幕): コース・レギュレーション △3 の寸法で作った。写真から取ったのは色と質感
- **背景** (コースの外): 会場を写した写真と、公開されている動画から、3D Gaussian Splatting (3DGS) で復元した。補正に [Difix3D+](https://github.com/nv-tlabs/Difix3D) を使った
- **信号機と車**: Unity の部品をそのまま重ねる (信号は走行中に変わるため)
- 変わるのは**カメラ画像だけ**。物理・壁との接触・LiDAR は `vehicle_sim` のまま

背景に写っていた人は、立体のデータそのものをぼかしてある。車の高さだけでなく、立った高さや近くから見ても顔が分からないことを、72 か所の画像で確かめた。そのため、机と椅子のまわりは色がぼんやりしている。

**会場のデータの扱い**: このリポジトリの MIT ライセンスは、会場のデータ (venue.ply) には及ばない。元の写真・動画の権利は、それぞれの撮影者にある。シミュレーションの用途で使い、差し支えがあれば Issue で知らせてほしい (配布を止める)。

## 今の状態 (v0.4.1)

- 会場のデータ (venue.ply、約 134 MB) は [Release v0.4.0](https://github.com/mizuno0522/jetracer_sim/releases/tag/v0.4.0) で配っている。`get_venue.sh` で取る
- 組み立て済みの Linux 用プレイヤーは [Release v0.4.1](https://github.com/mizuno0522/jetracer_sim/releases/tag/v0.4.1) にある。`./scripts/get_unity_player.sh` で取る (v0.3.0 のプレイヤーは立体の会場を描けない)
- **Linux では Vulkan が要る。** プレイヤーは何も指定しないと OpenGL Core で起動し、OpenGL では立体の会場を描けない (GaussianSplatting の compute が作れない)。
  `sim_host.launch.py` は `venue:=` を付けたとき `-force-vulkan` を渡す (v0.4.1 から)。プレイヤーを直接起動するときは自分で `-force-vulkan` を付ける。
  OpenGL で起動したときは、プレイヤーのログに `[GsVenue] OpenGLCore では描けない` と出て、従来の見た目で動く。会場なし (`venue:=` なし) は従来どおり OpenGL
- Linux (Unity 6000.0.83f1、AMD Radeon、Vulkan) と ROS 2 で、車載カメラに会場が写り、毎秒 15 枚出ることを確かめた (2026-12-28)。Mac は Unity 6000.7.1f1 で確かめた

## 使い方

```bash
./scripts/get_unity_player.sh             # 組み立て済みのプレイヤー (v0.4.1)。自分で組み立てるなら ./scripts/build_unity.sh
./scripts/get_venue.sh                   # 会場のデータ (約 134 MB) → ~/jetracer/unity/venue.ply
ros2 launch minicar_sim sim_host.launch.py unity_player:=auto venue:=$HOME/jetracer/unity/venue.ply
```

| launch 引数 | Unity の引数 | 内容 |
|---|---|---|
| `venue:=<絶対パス>` | `-gsply` | 会場の `.ply`。空 (既定) なら従来の見た目。`~` は展開されないので `$HOME` で書く |
| `venue_chase:=1` | `-gschase 1` | 追従視点 (人が見る画面) にも立体の会場を描く。重いので既定は 0 |

- `unity_player:=auto` で `venue:=` を付けると **Built-in 版**を選ぶ。URP 版・HDRP 版では試していない
- 既定 (`venue_chase:=0`) では、追従視点は従来の CG のままで、少し暗く見える。車載カメラの画像には影響しない
- ファイルが無いときは従来の見た目で動き、プレイヤーのログに `[GsVenue] ファイルが無い` と出る

### カメラ画像の明るさ・色・流れ

`vehicle_profile` の `camera.realism.highlight_max` が 0 (既定) のとき、立体の会場では次の値を自動で使う。実車のカメラ画像に合わせた値。
自分の値を使うときは `highlight_max` を 0 より大きくし、ほかの項目も `vehicle_profile` に書く。

| 項目 | 値 | 意味 |
|---|---|---|
| `highlight_max` | 250 | 明るい側 5 % の上限。白い板が真っ白に飛ぶのを防ぐ |
| `exposure_target` | 132 | 自動露出の目標 |
| `saturation` | 0.72 | 色の鮮やかさ |
| `tint` / `tint_edge` | [0.901, 0.969, 1.421] / [0.615, 0.500, 0.848] | 画面の中央 / 端の、赤・緑・青の倍率。JetRacer のカメラの青紫がかった色を再現する。`[1, 1, 1]` で色を変えない |
| `veil` | [0.041, 0.045, 0.073] | 黒の浮き。実車では黒い幕が暗い灰色に写る。`tint` を自分で決めたときは、これも自分で決める |
| `shutter_s` | 0.015 | 露光時間 [s]。車速と旋回に合わせて画像が流れる |

## 速さ

Mac (Apple M1) で、記録した 3 台の走りを ROS の代わりのプログラムから送って測った。**ROS 2・Linux・Jetson とつないだ計測はまだ**。

| 条件 | 画像の枚数 | 位置を送ってから画像が戻るまで |
|---|---|---|
| 会場あり (224×224・15 Hz の設定) | 15.0 枚/秒 | 中央値 68 ms・95 % 80 ms |
| 会場なし (同じ設定) | 15.0 枚/秒 | 中央値 51 ms・95 % 63 ms |

追従視点にも描くと (`venue_chase:=1`)、30 Hz の設定で 30 → 8.4 枚/秒 (3 台) まで落ちた。

## 注意

- **見た目の版が変わると、画像で学習したモデルの成績も変わる。** 学習・評価は同じ設定で行う
- 背景は写真の足りない所がにじんでいる (ガラス越しの景色・植木・ロープのまわり)。補正 AI が描いた部分もあり、会場の正確な記録ではない
- ③ライトかく乱のステージライト・棒・床の光の点は、立体の会場でも従来の部品を重ねて描く (外周経路だけが通る。近道では通らない)。床や板の色そのものは光で染まらない
- 車の下の影は、縁をぼかした黒い板で代用している

## 部品

描画には [UnityGaussianSplatting](https://github.com/aras-p/UnityGaussianSplatting) (MIT) を `unity/gaussian-splatting` に入れて使う。元の版は `0cc0bf8`。変えたのは次の 3 点で、コードに「追加 (minicar)」と書いてある。

1. 描くカメラを選べるようにした
2. 中心が画面の 1.3 倍より外にある粒を描かない (広角で灰色のかすみになっていた)
3. カメラがコースの中にいる間は、コースの外の粒を必ず奥に描く (手前の板に筋が出ていた)

作り方と失敗の記録: [自動運転ミニカーバトルシミュレータ改善の記録](https://claude.ai/artifact/6Aa5bB55LVUaSxj73ZavWK)
