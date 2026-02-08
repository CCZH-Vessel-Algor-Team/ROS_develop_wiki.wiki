## play参数

```bash
--clock    # 用于回放时同时输出虚拟时钟信息
--loop     # 循环回放
```

## Bag文件的版本升级

ROS2 Humble使用sqlite进行bag数据储存，相较ROS2 Jazzy的mcap格式，其处理相对不便（例如，不少绘图GUI支持直接读取mcap，但对于SQL却需要插件）。这里仅给出转换Humble bag文件至Jazzy bag文件的参考指令：

```Bash
cat <<EOF > h2j_convert.yaml
output_bags:
  - uri: converted_bag_name
    storage_id: mcap
    all: true
EOF

ros2 bag convert -i /path/to/humble_bag -o h2j_convert.yaml
```