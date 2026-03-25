# FlatBuffers vs ROS2 CDR：Python 读写性能基准测试结论

> 测试环境：50000 帧 PoseStamped / PoseInFrame 数据，100000 条 Float32MultiArray / FloatArray 消息

---

## 写入性能（编码 + 写 MCAP）

| 方法 | Time (ms) | Time Ratio | Size (KB) | Size Ratio | 说明 |
|------|-----------|------------|-----------|------------|------|
| ROS2 | 1327.06 | 1.00x | 2918.86 | 1.00x | 基准线，PoseStamped CDR 序列化 |
| ROS2 Array(list) | 1326.67 | 1.00x | 2948.84 | 1.01x | Float32MultiArray，输入为 list |
| ROS2 Array(ndarr) | 1321.46 | 1.00x | 2948.84 | 1.01x | Float32MultiArray，输入为 ndarray |
| FLB | 1416.21 | **1.07x** | 3039.53 | 1.04x | PoseInFrame FlatBuffers 编码 |
| FArray(list) | 871.80 | **0.66x** | 2968.60 | 1.02x | FloatArray，输入为 list |
| FArray(ndarr) | 846.68 | **0.64x** | 2968.60 | 1.02x | FloatArray，输入为 ndarray |

## 读取性能（读 MCAP + 解码）

| 方法 | Messages | Time Ratio | 说明 |
|------|----------|------------|------|
| ROS2 | 50000 | 1.00x | 基准线，C 扩展反序列化 |
| ROS2 Array | 100000 | 1.13x | Float32MultiArray 解码 |
| ROS2 Array->ndarray | 100000 | 1.21x | 解码后再 `np.array(msg.data)` |
| FLB | 50000 | 1.07x | 完整解码为 Python dict |
| FLB Partial | 50000 | 1.07x | 只解码部分字段为 dict |
| FLB ZeroCopy | 50000 | **1.27x** | 零拷贝逐字段访问，无 dict |
| FArray | 100000 | **0.74x** | `ValuesAsNumpy()` 零拷贝 |
| FArray Partial | 50000 | **0.37x** | 单通道 `ValuesAsNumpy()` |

---

## 关键结论

### 1. Python FlatBuffers 逐字段访问没有性能优势

`FLB ZeroCopy`（1.27x）反而是最慢的。原因：

- Python FlatBuffers binding 的每次属性访问（如 `.Position().X()`）都需要：
  1. 查表定位 vtable offset
  2. 从 buffer 读取字节
  3. **创建 Python float 对象**
- 访问 7 个字段（xyz + qxqyzw）意味着 7 次上述流程 + 额外的中间对象（`Position()`、`Orientation()`）
- ROS2 的 `deserialize_message` 底层是 **C 扩展一次性反序列化**，单次调用开销远低于多次 Python 层属性访问

### 2. FlatBuffers 的 Python 性能优势在于 numpy view 零拷贝

`FArray`（0.74x）是唯一显著快于 ROS2 的方案：

- `ValuesAsNumpy()` **一次调用**直接返回 buffer 上的 numpy view
- 无 Python 对象创建，无内存拷贝，无循环
- 对比 ROS2 Array->ndarray（1.21x），FArray 快约 **1.6 倍**

### 3. 结构化消息在 Python 中 FlatBuffers 不如 ROS2 CDR

- FLB（1.07x）和 FLB Partial（1.07x）均慢于 ROS2（1.00x）
- Partial 解码没有带来明显提升，说明瓶颈不在字段数量，而在 Python binding 本身的调用开销
- 构造 dict 的开销（FLB vs FLB ZeroCopy）反而不是主要因素

### 4. 写入端同样印证了上述规律

- ROS2 三种方式写入耗时几乎相同（~1327ms），说明 CDR 序列化开销稳定
- FLB 结构化消息写入（1.07x）略慢于 ROS2，与读取端结论一致
- **FArray 写入显著更快**：list 输入 0.66x，ndarray 输入 0.64x，比 ROS2 快约 **36%**
- 文件大小差异不大（1.00x ~ 1.04x），性能差异主要来自编码过程而非数据体积

### 5. 实践建议

| 场景 | 推荐方案 | 原因 |
|------|---------|------|
| 高频数值数据（关节角、传感器） | **FlatBuffers FloatArray** | numpy 零拷贝，读写均最快 |
| 需要第三方可视化的结构化数据 | ROS2 CDR 或 FLB 均可 | Python 下性能相近 |
| 需要极致解码性能的结构化数据 | **ROS2 CDR** | C 扩展反序列化在 Python 中更快 |

> **核心原则：Python 场景下，FlatBuffers 的优势在于批量数据的 numpy view 零拷贝，而非结构化消息的逐字段访问。**
