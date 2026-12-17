# Droneer X6

[编译、烧录、配置与装机检查手册](../../../docs/X6/guide.md)

在仓库根目录执行 `bash docs/X6/build.sh droneer`，默认构建 X 四旋翼、CF INS 和内嵌 FMTIO。输出位于 `target/droneer/x6/build/`。ECL 版使用 `bash docs/X6/build.sh droneer-ecl`。

仅适用于匹配的 5801 引导器和 0x08020000 应用偏移。首次启动可能自动更新 F103。拆桨并断开动力和舵机供电后再烧录。
