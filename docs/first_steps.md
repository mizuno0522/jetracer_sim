# はじめての環境づくり

ROS 2 を使ったことがない人のための入口です。まず車が走るところを見て、そのあと必要な人だけ本格的な環境を作ります。

## 1. 取ってきて、調べる

ターミナル（文字で命令を打つ画面）を開いて、1 行ずつ打ちます。Windows では、先に下の「Windows の人へ」を見てください。

```bash
git clone --depth 1 https://github.com/mizuno0522/jetracer_sim.git
cd jetracer_sim
./scripts/doctor.sh
```

`doctor.sh` は、このパソコンで何ができるかと、足りない物、**次に打つ命令**を表示します。調べるだけで、何も変えません。
困ったときは、いつでもこれを打ってください。

## 2. どちらで動かすか

| | A. お試し | B. 本格的に使う |
|---|---|---|
| 使えるパソコン | Mac、Windows、Linux | Ubuntu 22.04 のパソコン、Jetson |
| 入れる物 | Docker だけ | ROS 2 Humble など（スクリプトが入れます） |
| 見え方 | ブラウザ。簡単な描画 | Unity の画面（x86_64 のパソコン） |
| できること | 車を走らせる、値を見る、設定を変える | 左の全部と、自分の JetRacer のコードを走らせる、録画、学習 |

はじめての人は A がおすすめです。

## 3. A. お試し（Docker）

1. [Docker](https://docs.docker.com/get-started/get-docker/) を入れて、起動する
2. 車を走らせる。初回は部品を取ってくるので数分かかります

   ```bash
   ./scripts/try_docker.sh
   ```

3. ブラウザで <http://localhost:8080/stream?topic=/camera/image_raw&width=672&height=672&qos_profile=sensor_data> を開く。車が見ている景色が動きます
4. 別のターミナルで、走っている車の中をのぞく

   ```bash
   ./scripts/try_docker.sh shell
   ros2 node list                                # 動いているプログラムの一覧
   ros2 topic hz /imu                            # 1 秒に何回届いている？（止めるときは Ctrl+C）
   ros2 topic echo --once /sim/ground_truth      # いまの場所、速さ、周回
   ```

5. 止めるときは、はじめのターミナルで Ctrl+C

正しく動くかをまとめて確かめるときは `./scripts/try_docker.sh test`。最後に `smoke test PASS` と出れば成功です。

### Windows の人へ

1. PowerShell を管理者として開き、`wsl --install -d Ubuntu-22.04` を打って再起動する
2. Docker Desktop を入れ、Settings → Resources → WSL integration で Ubuntu-22.04 を有効にする
3. これから先の命令は、全部「Ubuntu」の画面で打つ

## 4. B. 本格的に使う（Ubuntu 22.04、Jetson）

パソコンなら `pc`、Jetson なら `jetson` を指定します。`--no-net` を付けると、ネットワークの設定は変えません。

```bash
sudo ./scripts/setup_host.sh pc --no-net
./scripts/build.sh
./scripts/run_sim_local.sh
```

ここまでで車が走ります（Unity なし）。Unity の画面で見るには、パソコンで続けて次を打ちます。

```bash
./scripts/setup_ws.sh
./scripts/build.sh
./scripts/get_unity_player.sh
source scripts/sim_env.sh
ros2 launch minicar_sim sim_host.launch.py unity_player:=auto
```

次に読むもの：

- 自分の JetRacer のコードを走らせる → [for_teams.md](for_teams.md)
- パソコンと Jetson をつなぐ → [setup.md](setup.md)

## 5. うまくいかないとき

| こうなった | こうする |
|---|---|
| `permission denied`（Docker） | Docker が起動しているか見る。Ubuntu なら `sudo usermod -aG docker $USER` のあと、ログインし直す |
| `port is already allocated` | 8080 番がほかで使われています。`PORT=8081 ./scripts/try_docker.sh` で起動し、ブラウザの番号も 8081 にする |
| ブラウザに何も出ない | 起動から 10 秒ほど待って、開き直す。アドレスの最後の `qos_profile=sensor_data` も必要です（無いと、受け取り方の約束が合わず届きません） |
| `ros2: command not found` | `source scripts/sim_env.sh` を打つ。ターミナルを開くたびに必要です |
| `Package 'minicar_sim' not found` | `./scripts/build.sh` のあと `source scripts/sim_env.sh` |
| 車が動かない | `ros2 topic pub --once /run std_msgs/msg/Bool "{data: true}"` で、スタートの合図を出す |
| どれでもない | `./scripts/doctor.sh` の結果を貼って、GitHub の Issue で聞いてください |

お試しの描画は、本物のカメラの見え方とは違います。画像を使う AI の学習や、タイムの比較には B を使ってください。
