# 300 mmモデル

標準の16軸モデルは `robot.urdf` と `mujoco/robot.xml` です。パンチルトの差分は `pan_tilt.urdf` と `mujoco/pan_tilt.xml` にあり、サーボ2台、取り付け部品、正面RealSenseと光学TFを含みます。

パンチルト付きの18軸モデルを使うには、機体YAMLで次を指定します。

```yaml
model: 300mm
modules: [pan_tilt]
```

標準機に正面カメラを固定する場合は、実際の取付位置に合わせてTFを定義します。

SDKとROS 2は起動時に差分を読み込みます。SDKのPython APIからは `load_config(path).options.robot_urdf()` で組み立てたXMLを取得できます。

リポジトリ直下から `uv` でMuJoCoビューアを起動します。MuJoCoとPyYAMLは `uv` が用意します。MacとLinuxでコマンドは共通です。

```sh
uv run models/300mm/mujoco/load_model.py
```

パンチルト付きの18軸モデルを開く場合は、`--config` に `modules: [pan_tilt]` を指定した機体YAMLを渡します。
