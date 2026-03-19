# ●コンパイル手順
## 必要なライブラリ
1. OpenGL: 最初から入ってる?
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install freeglut3-dev
    ```
1. Boost: 
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install libboost-all-dev
    ```
1. PCL(Point Cloud Library):
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install libpcl-dev
    ```
1. assimp:
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install libassimp-dev
    ```
1. OpenCV:
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install libopencv-dev
    ```
1. Mesa: Mesaのコンテキスト上にOpenGLを用いて描画するので、ビデオカードは不要。つまりX Windowは不要である。
    Ubuntuでは以下の通り。
    ```
    $> sudo apt install libosmesa6-dev
    ```
1. cpplinq:[ここ](https://github.com/mrange/cpplinq)からダウンロードし、/usr/localの下に置く。
1. その他にインストールしたもの
    ```
    $> sudo apt install libusb-1.0
    ```

## コンパイル手順
depth_generator/depth_generator_without_x/depth_generator_without_xの直下に移動する（Makefileがある場所）。必要に応じてMakefileを書き換えてください。そのあと、makeを打つ。C++17が必要です。また、pcl-1.8の場合、以下の場所を書き換える必要があります。
- ObjectLoader.cppのstd::make_sharedをboost::make_sharedに変更する。
- #include <boost/make_shared.hpp>を先頭に追記する。

pcl-1.12のときは書き換える必要はない。pcl-1.12は標準ライブラリのmake_sharedを使ってます。また、
assimp-4は3Dフォーマット「off」を読めるが、assimp-5は読めないので注意せよ。適当な3Dフォーマット（STL）に変換してから読ませると良い。

# ●コマンドラインの使い方
① 2つのmodeがある。
- generator: あらかじめ設定した正多面体の頂点を視点とした画像を生成する。viewpointsを4,6,12,20から選択する。
- free: 経線の分割数(longitude_size)、緯線の分割数(latitude_size)を設定し、球面上の格子点を視点とした画像を生成する。

② 2つのphaseがある。
- depth: デプス画像を生成する。
- normal: 法線ベクトルの各成分をR,G,Bに変換したカラー画像を生成する。
## サンプル1
```
./depth_generator \
    --input  /home/ubuntu/data/depth_generator/inputs/MP001.stl \
    --output /home/ubuntu/data/depth_generator/outputs \
    --mode free \
    --longitude_size 3 \
    --latitude_size 5 
```
このとき以下のようにデプス画像（doc/fig1.jpg）が作成される（backlogだと画像が表示されない）。

<img src="./fig1.jpg" width=500>

## サンプル2
```
./depth_generator \
   --input  /home/ubuntu/data/depth_generator/inputs/MP001.stl \
   --output /home/ubuntu/data/depth_generator/outputs \
   --mode generator \
   --viewpoints 20 \
   --scale on \
   --scale_value 0.95 \
   --phase depth
```
このとき20枚のデプス画像が作られる。

## 引数の説明
- input: 入力ファイルへのパス
- output: 出力フォルダへのパス
- mode: generatorかfreeを渡す(上記の説明①を参照せよ)。デフォルト値はgenerator。
- phase: depthかnormalを渡す(上記の説明②を参照せよ)。デフォルト値はdepth。
- scale: onかoffを渡す。onのとき次のscale_valueの値が使われる。デフォルト値はon。
- scale_value: 画像の中の物体の大きさを指定する。大きな値ほど物体は大きくなる。デフォルト値は0.95。
- number: 法線ベクトル作成時に使う周辺の点の数。デフォルト値は10。
- viewpoints: 4,6,12,20から選ぶ。視点の数。phaseがdepthのときに使われる。
- longitude_size: 経線の分割数（上の画像を参照せよ）。
- latitude_size: 緯線の分割数（上の画像を参照せよ）。

# ●視点移動の仕組み
1. 以下の画像（./doc/fig2.jpg）に示すように最初にカメラをz軸遠方から原点方向を向くように置く。y軸方向が上方向である。
1. このカメラを視点方向に回転するため、glRotated(angle, x, y, z)を使う。ここで引数angleは回転角、(x,y,z)は回転軸である。詳細はコードを参照せよ。

<img src="./fig2.jpg" width=300>

始状態のカメラ位置は常にｚ軸遠方である。ここから各視点位置に移動するので生成される画像に少々違和感を感じるかもしれない。
経線に沿って移動し、そのあと緯線に沿って移動とした方が良いかもしれない。