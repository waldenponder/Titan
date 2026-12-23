# Titan

## Visual Studio 文件夹模式

1. 在 VS2026 中选择 **文件 → 打开 → 文件夹**，打开 `D:\Titan`。使用 VS2022 时也需安装 **用于 Windows 的 C++ CMake 工具**。
2. 在工具栏选择下表中的预设。CMake 使用 Ninja，每种配置的产物分别放在 `out/build/<预设名>` 下。
3. 选择 **DeduplicatorTest.exe** 作为启动项。按 **Ctrl+Shift+B** 编译，按 **F5** 启动。

| 预设 | Titan 运行库 | 第三方库 | 适用场景 |
| --- | --- | --- | --- |
| `x64-debug` | /MDd | Debug | 在 Titan、OCCT、OSG 源码中下断点 |
| `x64-relwithdebinfo` | /MD | Release | 带符号调试优化后的 Titan |
| `x64-release` | /MD | Release | 测量性能 |

在查看器中用左键旋转，中键平移，滚轮缩放，空格复位，Esc 退出。

## CMake 目标组织

`src/` 下每个目标独占一个目录，源码、头文件和 `CMakeLists.txt` 放在一起。`src/ShapeDeduplicator/` 是几何去重算法静态库，`src/DeduplicatorTest/` 是 OSG 可视化测试程序。

新增目标时，在 `src/` 下创建同名目录，并由根 `CMakeLists.txt` 通过 `add_subdirectory()` 引入。只编译可视化测试程序及其依赖可执行 `cmake --build --preset x64-debug --target DeduplicatorTest`。

测试程序位于 `tests/<目标名>/`，由根工程在 `if(BUILD_TESTING)` 内引入。旧版匹配器 `TranslationDedup` 仅供 `tests/dedup_test/` 使用，随该测试程序维护。

## 外部 SDK

| CMake 接口目标 | 配置文件 | 默认目录 |
| --- | --- | --- |
| `Titan::OCC` | `cmake/OCC.cmake` | `D:\3rd\occt-7.5.3p5` |
| `Titan::OSG` | `cmake/OSG.cmake` | `D:\3rd\osg-3.7.0` |
| `Titan::TBB` | `cmake/OneTBB.cmake` | `D:\3rd\tbb`（oneTBB 2022.2.0） |
| `GerberParser` | `src/GerberParser/CMakeLists.txt` | `D:\3rd\gerber-parser` |
| `Titan::Clipper2` | `cmake/Clipper2.cmake` | `D:\3rd\Clipper2` |

首次配置前准备两个源码库。以下为通过测试的版本，路径可通过 CMake 缓存变量 `GERBER_PARSER_ROOT` 和 `CLIPPER2_ROOT` 修改。

```powershell
git clone https://github.com/hsiang-lee/gerber-parser.git D:/3rd/gerber-parser
git -C D:/3rd/gerber-parser checkout 5545588bd256b2f1dccfd9ce6defdc1d71b124fc
git clone https://github.com/AngusJohnson/Clipper2.git D:/3rd/Clipper2
git -C D:/3rd/Clipper2 checkout 4be4655694d7e15e76ac6bfe9024fa534eed3428
```

`GerberParser` 静态库包含 Titan 文档模型、上游解析核心和日志模块，无需 Blend2D。链接该目标即可使用 Clipper2。上游遇到解析错误可能返回部分数据，CMake 在构建目录生成一份检查返回值的实现，保留外部源码原样。

OCCT 和 OSG 各自共用一套 include。Release 使用 lib 和 bin。Debug 使用 debug/lib 和 debug/bin，PDB 与 DLL 放在一起。完整源码位于各自 SDK 的 source 下。OCCT 的两套 DLL 同名，请保留独立的搜索路径。项目只引用外部库，无需复制 DLL、LIB 或修改系统 PATH。

所有预设默认启用 `TITAN_USE_TBB`。Windows 首次配置时若缺少 TBB，CMake 自动下载 [oneTBB 官方 Windows 预编译包](https://github.com/uxlfoundation/oneTBB/releases/download/v2022.2.0/oneapi-tbb-2022.2.0-win.zip)，校验 SHA-256 后解压至 `D:\3rd\tbb`。离线时可提前将同名 ZIP 放在 `D:\3rd`。已安装完整 SDK 时无需联网。

TBB 导入库在 `lib/intel64/vc14` 下，DLL 和 PDB 在 `redist/intel64/vc14` 下。Debug 使用 `tbb12_debug.dll`，Release 和 RelWithDebInfo 使用 `tbb12.dll`。官方压缩包里的 Git 忽略规则可能导致重新克隆后缺少 DLL 或 LIB，配置时会为该版本补齐缺失的四个核心文件，不覆盖已有文件。

### 调试第三方源码

选择 `x64-debug`，启动后在 **调试 → 窗口 → 模块** 检查 TKMesh.dll 和 osg202-osgViewerd.dll 的路径及符号状态。可在以下位置设置断点。

- OCCT 的 `source/src/BRepMesh/BRepMesh_IncrementalMesh.cxx` 中的 `BRepMesh_IncrementalMesh::Perform`。
- OSG 的 `source/src/osgViewer/Viewer.cpp` 中的 `osgViewer::Viewer::realize`。

OCCT 的 PDB 记录源码根目录 `D:\workspace\3rd\occt-7.5.3p5\source`，OSG 的 PDB 记录 `F:\OpenSceneGraph`。移动源码后，若 VS 提示找不到文件，按上述相对路径选择对应 SDK 的 source 下的文件。保留源文件校验，避免打开其他版本。

## Gerber 查看器

在 VS 中选择 `GerberViewer.exe` 启动，默认显示 `src/GerberViewer/demo.gbr`。可在调试参数里传一个文件路径。拖动平移，滚轮以鼠标位置为中心缩放，空格适配全图，Esc 退出。下例在 VS x64 开发者 PowerShell 中打开随库提供的底层样例。

```powershell
cmake --preset x64-release
cmake --build --preset x64-release --target GerberViewer GerberParserTest
ctest --preset x64-release -R "GerberParserTest|gerber_scene"
$env:PATH = "D:\3rd\osg-3.7.0\bin;$env:PATH"
$viewer = ".\out\build\x64-release\GerberViewer.exe"
$file = "D:\3rd\gerber-parser\tests\test_data\gerber\gerber_files\2301113987-c-gbl"
& $viewer $file
```

追加 `--check` 可验证场景构建和三角形面积，无需显示器。`--smoke` 绘制两帧并检查像素，`--snapshot out/view.ppm` 另存实际渲染结果。

`titan::GerberDocument::read(path)` 读取单个文件，`parse(text)` 接受内存文本。坐标统一为整数纳米，除以 `perMm` 得到毫米。光圈表按 D 码存储局部轮廓。曝光层按文件顺序保存极性、阵列参数和图元。圆形走线保存中心线，矩形走线保存扫掠轮廓，曲线已离散。修改图元后调用 `compose()` 重建 `copper`。查看器对合成轮廓连同孔洞做三角剖分，按原坐标方向从上方观察。

当前面向 RS-274X 单文件几何。独立的 X2 属性块会跳过，宏光圈依赖上游输出，复杂宏的清除极性未完整支持。整图负片需要额外的板框边界，暂不接受。未合并 Excellon 钻孔或其他文件。

## 命令行复现

在包含 Ninja 的 VS x64 开发人员命令提示符中执行以下命令。

```text
cmake --preset x64-debug
cmake --build --preset x64-debug
ctest --preset x64-debug
```

CTest 中的 `ShapeDeduplicatorTest` 覆盖输入顺序、世界坐标、空项和网格共享。`CurvedShapesTest` 覆盖解析曲面、退化边、曲线、样条控制点与权重、裁剪、接缝、超大跨度组合件和已有网格。`dedup_scene` 运行 `DeduplicatorTest.exe --check` 验证 OSG 场景。运行 `DeduplicatorTest.exe --smoke` 可绘制两帧、验证三种模型的颜色并自动退出。旧版映射接口仅用于 `dedup_test` 和 `dedup_mixed` 回归测试。

## 去重与渲染

链接 CMake 目标 `ShapeDeduplicator`，包含 `ShapeDeduplicator.h`。原有的 `DeduplicateShapes(input, 1e-7)` 继续可用。若需要统计和网格共享，建议在导入后、首次三角化前执行以下步骤。

```cpp
ShapeDeduplicator::Statistics stats;
auto output = ShapeDeduplicator::Execute(input, 1e-7, &stats);
const auto rootCount = ShapeDeduplicator::MeshUnique(output, 0.02, 0.12);
```

输出与输入等长、顺序相同，空项保留。重复件通过 `Moved()` 共享代表件的根 `TShape`，各自的 `Location` 还原世界位置。对非空输出调用 `IsPartner()` 即可判断是否共享。去重保留带三角网格、三维折线或网格边折线的原件，避免覆盖不同 LOD。若要释放被替换的几何，需要释放原数组及其他引用。

### 判重范围

- 只引入平移。顶点范围和哈希用于筛选，最终直接对照原始代表件复核拓扑顺序、方向、共享关系、边、面和裁剪。控制点、顶点和几何中心按模型单位比较距离。圆柱、圆锥、球面、圆环、圆弧和椭圆的轴向与半径等固有参数要求一致。
- B-Spline 和 Bézier 检查控制网及权重，B-Spline 还核对节点、重数和周期性。非平面裁剪曲线要求 UV 表示一致。遇到不支持的几何表示时尝试完整的归一化 BRep 比较。拓扑顺序或参数化不同的等价模型可能保留多份。
- 坐标或跨度过大、有效精度不足时保留原件。例如默认容差下，参与精度保护的坐标绝对值超过约 2.8×10⁷ 时会跳过去重。单个候选组最多比较 64 轮，剩余未确认项保留。
- 批量索引只存固定大小的特征，完整签名按需重建。统计包含 `inputCount`、实际替换数量 `mergedCount`、耗时 `elapsedMs`、已有网格跳过量 `skippedMeshed`、初筛精度跳过量 `skippedPrecision` 和达到轮数上限的剩余量 `skippedLimit`。`largestSignatureBytes` 只统计单个签名的数据大小，不代表进程峰值内存。若临时分配抛出 `std::bad_alloc`，恢复已分配的输出数组并设置 `memoryFallback`。最初分配输出数组仍需足够内存。

### 网格写入

`MeshUnique` 按根 `TShape*` 去重，在根局部坐标系执行三角化，返回处理的非空根数。线性偏差为绝对值，角度单位为弧度。不同根可能共用面或边，因此各根依次处理，默认开启单次 OCCT Mesh 内部并行。避免并发调用写入同一批拓扑。网格缓存对所有共享引用可见，包括输入中的代表件。需要保留已有 LOD 时，不要对这部分输入再次调用 Mesh。

仅显式指定 `-DTITAN_USE_TBB=OFF` 时，去重才使用 OCCT 线程池。示例在世界坐标独立构造 12 个实体，去重后只对 3 个根三角化。OSG 每组共享一个 Geode，使用 MatrixTransform 应用根 Location，仍逐实例绘制。
