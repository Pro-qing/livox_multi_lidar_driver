# 内置依赖

功能包从以下固定提交的源码构建静态库。每个目录保留上游的头文件、库源码和许可证。

| 依赖 | 版本 | 提交 | 源码归档 SHA-256 |
| --- | --- | --- | --- |
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) | `v1.3.1` | `f5d9375f84efe2b15bc0a052d3e18482ed13adf4` | `f469dc57b38cd64c71381eb54d9525bfc3574feb0152c2b65239283107c4fa29` |
| [yaml-cpp](https://github.com/jbeder/yaml-cpp) | `0.8.0` | `f7320141120f720aecc4c32be25586e7da9eb978` | `2fd3bf695ccc056835a70dd6d3046312cc1004e8338b8b5c91646918a27b7ef6` |
| [JsonCpp](https://github.com/open-source-parsers/jsoncpp) | `1.9.6` | `89e2973c754a9c02a49974d839779b151e95afd6` | `fbdcd9beff428968710f339b15ae3911e295a5a71da0cbadbdd631d7a5aeaaee` |

构建由本目录的 `CMakeLists.txt` 管理。Livox-SDK2 自带的 FastCRC、RapidJSON、spdlog 和 fmt 随 SDK 一并保留。
