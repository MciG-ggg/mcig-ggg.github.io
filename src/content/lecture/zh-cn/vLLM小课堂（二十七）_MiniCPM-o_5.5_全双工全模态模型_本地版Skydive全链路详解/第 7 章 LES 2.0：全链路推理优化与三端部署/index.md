---
title: 第 7 章 LES 2.0：全链路推理优化与三端部署
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: LES 2.0 四层流水线与全套优化：P/D 两阶段预读、容错、多级缓存、层间并行、剪枝、算子重构、NPU/GPU 异构与 iPad 原型。
source_url: https://www.bilibili.com/video/BV1u7SjzzEvm/
toc: true
draft: false
---

```cardlink
url: https://www.bilibili.com/video/BV1u7SjzzEvm/
title: "vLLM小课堂（二十七）：MiniCPM-o 5.5, 震惊到眩晕瘫坐，史上最强全双工全模态模型，本地版skydive全链路详解"
description: "面壁智能蔡天驰讲 MiniCPM-o 5.5：全双工全模态的产品演示、OmniAgent-Flow 前后台协作、AgentBus 消息总线，以及 LES 1.0 / LES 2.0 端侧推理优化。"
host: bilibili.com
image: http://i0.hdslb.com/bfs/archive/12f099c0bbf2fd0ef984a470313eb50030ab2381.jpg
```

[← 返回《vLLM小课堂（二十七）》目录](../)

## 第 7 章 LES 2.0：全链路推理优化与三端部署

LES 1.0 的前瞻专家调度只覆盖 decode 阶段。到 5.5，模型要同时本地跑在移动端、PC 端和边缘端，LM 之外又多了 ViT、APM、TTS、Token2Wav 等模块，可用内存比 MiniCPM-V 4.7 时更紧；每一秒还要依次完成编码、prefill、decode 和语音生成，加速对象从 decode 扩展到整条序列 [1:26:29](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5189)。

### 从 decode 前瞻到全链路加速（C2 回翻）

C2「三年三代：智能密度逐级攀升」的三级是 2024 年 8B 上 iPad、2025 年 4B 上 iPhone、2026 年 35B-A3B 上手机。V4.7 只是一支 V 模型，5.5 在 LM 之外还带着视觉编码器、音频前端、TTS 与 Token2Wav，内存约束进一步收紧 [1:26:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5211)。1.0 的调度只在 decode 阶段做前瞻，2.0 要求在整个完整序列上加速，改动涉及流水线、调度、剪枝、计算和部署五处。讲者口播把三端点得很明确：移动端、PC 端、边缘端（具身机器人），都要能本地部署。

### C3 三端场景：移动端、PC 端与边缘端

C3 标题「MiniCPM-o 5.5：基于 LES 2.0 扩展至三端场景」，副标题「本次新进展」；三栏按设备内存和用途分档 [1:26:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5200)：

| 场景 | 设备与内存档位 | 目标 |
| --- | --- | --- |
| 移动端 | 手机 12 GB · 平板 16 GB | 端侧全双工全模态实时交互 |
| PC 端 | 16 GB 及以上 | 完整优化与长期驻留体验 |
| 边缘端（具身） | 边缘盒子 · 机器人 | 面向具身智能与边缘部署 |

### C4 双重约束：内存与每 1 秒一帧

端侧全模态实时交互同时受两条硬线约束 [1:26:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5207)：

- **内存**：35B-A3B MoE 的权重有 20+ GB，设备可用内存只有 12–16 GB。专家权重放在固态存储上按需读取，而读取不能阻塞关键路径。
- **时延**：每 1 秒一帧，帧内跑完整条链路——编码 → 预填充 → 解码 → 语音；输入流与输出流同时活跃、互不阻塞，单帧处理必须在 1 秒内完成 [1:27:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5233)。

### C5 四层流水线：多生产者—多消费者队列

C5「多生产者—多消费者队列：四层流水线，层间以队列衔接」把引擎画成四个阶段 [1:27:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5261)：

1. **采集与编码**：相机画面、麦克风音频与控制事件进入编码队列；视觉与音频两路编码并行，产出送入预填充队列。
2. **全双工推理**：预填充队列喂给 LLM 做预填充、解码与听说判定，结果进入 LLM 输出队列；文本响应和 Agent 调用都在这一步产生 [1:28:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5295)。
3. **语音合成**：Talker 从 LLM 输出队列取走语音单元，生成声学词元，写入声学词元队列。
4. **波形与播放**：Token2Wav Encoder → DiT → Vocoder 生成音频块，播放器以 24 kHz PCM 回调消费 [1:28:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5314)。

队列是有界 FIFO，队列满了生产者要等待，以此形成背压；同一推理线程串行访问模型上下文；多个消费者按各自节奏取用，队列两端都可以接多个生产者或消费者 [1:27:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5273)。

![C5 引擎总览：采集与编码 → 全双工推理 → Talker 语音合成 → Token2Wav 与播放四层流水线，层间以有界队列衔接](images/frame-5248.png)

讲者把整条链路概括成「一套严格的时间约束」：相机和麦克风采集、编码、特征提取、构造 prefill 队列、LM 解码、输出文本或音频，音频再交给 TTS 变声学词元、经 Token2Wav 生成波形播放 [1:28:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5323)。问题变成怎样让它在端侧实时跑起来，2.0 的工作由此分布在多个模块上。

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 900 300" width="100%" role="img" aria-label="LES 2.0 端侧每 1 秒一帧的推理链路示意图">
<defs><marker id="les2-arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="currentColor"/></marker></defs>
<g stroke="currentColor" stroke-width="1.6" fill="none" font-family="inherit">
<rect x="27" y="34" width="126" height="62" rx="6"/>
<text x="90" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">采集</text>
<text x="90" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">相机画面 · 麦克风</text>
<rect x="171" y="34" width="126" height="62" rx="6"/>
<text x="234" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">编码</text>
<text x="234" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">ViT · APM 两路并行</text>
<rect x="315" y="34" width="126" height="62" rx="6"/>
<text x="378" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">Prefill</text>
<text x="378" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">前瞻预读专家</text>
<rect x="459" y="34" width="126" height="62" rx="6"/>
<text x="522" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">Decode</text>
<text x="522" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">全双工 · 听说判定</text>
<rect x="603" y="34" width="126" height="62" rx="6"/>
<text x="666" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">Talker</text>
<text x="666" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">声学词元 → 波形</text>
<rect x="747" y="34" width="126" height="62" rx="6"/>
<text x="810" y="59" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">播放</text>
<text x="810" y="79" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">24 kHz PCM 回调</text>
<line x1="153" y1="65" x2="171" y2="65" marker-end="url(#les2-arrow)"/>
<line x1="297" y1="65" x2="315" y2="65" marker-end="url(#les2-arrow)"/>
<line x1="441" y1="65" x2="459" y2="65" marker-end="url(#les2-arrow)"/>
<line x1="585" y1="65" x2="603" y2="65" marker-end="url(#les2-arrow)"/>
<line x1="729" y1="65" x2="747" y2="65" marker-end="url(#les2-arrow)"/>
<text x="162" y="114" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">编码队列</text>
<text x="306" y="114" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">预填充队列</text>
<text x="450" y="114" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">LLM 输出队列</text>
<text x="594" y="114" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">声学词元队列</text>
<text x="738" y="114" text-anchor="middle" font-size="11" fill="currentColor" stroke="none">音频块队列</text>
<line x1="522" y1="96" x2="522" y2="150" marker-end="url(#les2-arrow)"/>
<text x="534" y="128" font-size="11" fill="currentColor" stroke="none">文本 / 工具调用</text>
<rect x="400" y="150" width="470" height="56" rx="6"/>
<text x="635" y="173" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">工具调用 / Agent：经 AgentBus 派发给后台</text>
<text x="635" y="193" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">前台不阻塞，结果异步回收</text>
<rect x="27" y="232" width="846" height="56" rx="6"/>
<text x="450" y="256" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">单帧预算 ≤ 1 秒：有界 FIFO 队列形成背压，四层流水线并发；同一推理线程串行访问模型上下文</text>
<text x="450" y="276" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">输入流与输出流同时活跃、互不阻塞；预读与计算重叠，使读取不阻塞关键路径</text>
</g>
</svg>

### 一、调度：预填充阶段也预读（C6）

1.0 只对 decode 做前瞻，2.0 把预读调度扩展到预填充（Prefill）阶段 [1:29:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5350)。C6「把预读调度扩展到预填充阶段」的对照是：

- 原方案按需读取：读 L0 专家 → 算 L0 → 读 L1 专家 → 算 L1 → 读 L2 专家 → 算 L2，读写串行，读取时间直接计入帧耗时。
- LES 2.0：预测下一层的候选专家，异步读取与当前层计算重叠；算 L0/L1/L2/L3 的同时把 L1/L2/L3 的候选专家搬进来。
- 预测只用于数据搬运，实际计算由真实 Router 决定，输出不变；同时限制预读并发，避免与按需读取争抢存储带宽。

![C6 P/D 两阶段预读：预填充阶段也提前预测下一层候选专家，异步读取与当前层计算重叠；预测仅用于搬运数据，输出不变](images/frame-5338.png)

讲者在 D 系列深色页「读取没有提前，只是不再占时间」上回看时，把 1.0 的处理方式与 2.0 的分工对照了一遍 [1:29:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5362)：

> 真路径决定输出，假路径只决定什么时候搬数据。

前瞻本身是普世的，所有 MoE 模型都能用上；讲者顺带回应弹幕：MiniMax 11 月开源的新模型把前瞻用到了 KV 上，这是另一条应用路径，M4 开源那一周会请 MiniMax 的同学来分享 [1:37:09](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5829)。

### 预读容错：按层决定是否相信预测（C7）

C7「预读容错：按层决定是否采用预测路由」给出判断链：上一层隐状态经残差逐层平滑累加，提前预测下一层的候选专家集合，再按层类型决定是否采用 [1:29:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5390)。

- **精度不敏感层**：直接用预测的专家集合完成本层计算。专家与路由权重出自同一组概率，结果自洽，也不用为少量失误的专家等待补读。
- **敏感层与整层常驻层**：保留本层真实 Router 的输出以保护精度；需要这样做的层只是少数。

1.0 的做法是选错就还原；讲者认为命中八成的候选后，错一个专家在多数层的影响很小，不一定需要还原 [1:30:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5405)。答疑里有人追问「怎么选敏感层」：敏感层针对特定模型、特定层确定，同尺寸的其他模型不能直接套用；1.0 的前瞻对所有 MoE 通用，2.0 这套有损改造需要逐模型适配，这是 1.0 与 2.0 的一处本质差异。

### 多级缓存：L1–L4 四级协同（C8）

预填充和 decode 都需要前瞻，也都需要缓存；2.0 把内存拆成一套公用的多级池 [1:30:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5419)。C8「多级缓存：四级协同提高跨帧专家复用率」的四级是：

| 级别 | 作用 |
| --- | --- |
| L1 解码窗口常驻 | 已驻留的专家直接参与计算 |
| L2 预读暂存 | 预读结果暂存，不淘汰缓存区 |
| L3 预填充写回 | 高频专家写回该层窗口 |
| L4 SSD 按需读取 | 未命中时按文件偏移读取 |

依据是相邻帧同一层选中的专家大量重合。设备内存本来就小，几个模块共用一套池 [1:30:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5434)。

### 权重存取优化：一次读取完整专家（C9）

常规权重布局按张量族分开存放：全部 gate、全部 up、全部 down 各在一处，读一个专家要三次分散读取。C9 改为专家连续布局：权重放进单个 GGUF 文件，每个 expert 的 gate/up/down 相邻，一次连续读取直接写入设备可见内存 [1:30:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5443)。讲者说每次都要从 SSD 读，所以权重需要重新规划存取。

### 层间并行：相邻两层同时计算（C10）

串行路径是层 A → B → C → D。C10「层间并行：同一输入同时送入相邻多层」把同一组 base 输入同时送进 A、B 两层计算，再按 Δ-merge 得到下一组 [1:31:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5476)：

$$
h_{\text{next}} = \text{base} + \sum_{i \in \{A, B\}} \bigl(\text{out}_i - \text{base}\bigr)
$$

两项输出都相对同一个 base 做增量，再叠回 base，等于两项并行结果之和减去一个 base。这项能力是可选开关，属于有损手段，需要机评和人评确认 [1:31:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5486)。

它为什么成立：剪枝之后一层只需要 2–3 个专家，原来够读 8 个专家的时间可以同时读两层、算两层 [1:32:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5542)。讲者在 D 页回看后回翻 C10，强调同样的算力预算下把「先读后算」改成「读算同时」。

### 二、剪枝：专家池与逐层 Top-K（C11–C12）

C11「专家池剪枝：保留权重不变，缩减专家池」按每 8 个专家保留 6 个，合计 256 → 192，按逐层专家敏感度决定裁掉谁 [1:31:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5494)。保留专家的量化数据逐字节不变，不重新量化；改变的只是每层的路由候选集合。

C12「逐层 Top-K 剪枝：预填充与解码分别建模」指出预填充和解码阶段的专家使用分布不同，要分别建模每层该保留几个专家 [1:31:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5502)。讲者补充，每层的 top-k 也一并剪枝，计算不必严格维持「每个 token 都走 8 个专家」。这两项剪枝还是层间并行的前提：能剪掉这么多专家，才有多余预算同时算两层。

### 三、计算：推理栈重构与多核心协同（C13–C14）

C13「重构推理栈与算子：去除冗余与调度开销」从 TTS 信号链下手：Talker 输出的 audio tokens 经 encoder conformer，走 5 步流匹配的 Token2Mel，再由因果声码器 Vocoder 生成 24 kHz PCM 流式交付。两件工程改造：以 C++ 重写 Token2Wav 全流程；Metal 算子做等价重构，覆盖卷积展开、权重预排、归约与投影 [1:32:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5557)。数学语义不变，改的是实现方式和数据组织，减少中间张量读写。讲者的评价是「讲出来比较无聊，但加速作用很多」，后面会持续给推理引擎提 PR。

C14「多核心协同：按模块特性分配计算单元」把模块分给两类核 [1:32:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5574)：

| 计算单元 | 运行模块 | 实现 |
| --- | --- | --- |
| NPU · CoreML | 视觉编码器 ViT、声学扩散模型 DiT | 整体导出为 CoreML，在 NPU 上执行 |
| GPU · Metal | 语言模型 LLM、语音合成 Talker、声码器 Token2Wav | 主干留在 GPU |

理由在功耗：NPU 计算时功耗更轻 [1:33:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5585)。MiniCPM-o 5.5 是持续在线的模型，每一秒都要跑；如果每个模块都用高功耗的核，跑几秒可以，长时间跑不住，所以能放轻的模块就放到轻的核上。混合量化也归在这一块工作里。

### 部署：一套引擎与 iPad 原型（C15–C16）

C15「一套引擎，覆盖多类端侧场景」列出移动端（手机·平板）、边缘端（具身）（边缘盒子·机器人）、PC 端（桌面·长期驻留）和 Web 与云端（浏览器·服务端 API）；核心是 **llama.cpp-omni** 统一推理引擎，同一套模型产物按设备内存与算力分档配置参数 [1:33:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5606)。云端的 API 服务、iPad 和 PC 端都复用这一套。答疑明确：端侧没有并发，单 session 就够；云端另有一套并发逻辑，本次没有展开。

C16「iPad：首个端侧全双工全模态实时交互原型」的链路是相机画面加麦克风 → 本地推理（全双工·全模态）→ 语音播报，边看、边听、边说，全程无需联网；体验放在端侧展台或模型展区 [1:33:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5620)。讲者提到现场那台 iPad 从上午到下午一直有人用，处于比较可用的状态。

![C16「iPad：首个端侧全双工全模态实时交互原型」：相机画面 + 麦克风 → 本地全双工全模态推理 → 语音播报，边看、边听、边说且全程无需联网](images/frame-5623.png)

讲者自评这段讲得比较快：通常大家更关心模型的逻辑，端侧推理不那么受关注；主持人在旁边回应，这块反过来学到很多，讲者表示会持续给推理引擎提 PR [1:34:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5640)。

### 有损手段的验证

2.0 用了不少有损手段：层间并行、专家池剪枝、逐层 Top-K 剪枝、混合量化，都要逐项做大量验证，机评和人评都要过 [1:34:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5686)。机评有两层：公开 benchmark 的结果与公开榜单一致；另有内部自定义数据集做测试。人评在部署上线后由同学测试、打人评分数。

围绕原型的三条答疑：

- **打断延迟**：每一秒才是一个 trunk，用户语音打断落在 trunk 尾部时可在一秒内响应；落在窗口后半段则要一秒多 [1:35:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5748)。
- **最低配置**：较新的 iPad 和 iPhone 可以，部分安卓旗舰也可以；千元机目前还跑不动 [1:40:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6000)。
- **是否 training-free**：2.0 仍然是 training-free [1:40:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6025)。

回翻 C15、再回看 D 页「复用下一层 Router，预读候选向量」的片段里，讲者把 1.0 与 2.0 的适配难度放在一起收束：1.0 比较朴实，所有 MoE 模型都能套；2.0 做不到拿来就上线，需要额外适配 [1:39:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5970)。

### 讲者自评与 C17「谢谢聆听」

C17 是「谢谢聆听」页，副标题「TECH DAY 2026 · 技术分论坛 · 极致计算｜Omni 高效推理 · LES 2.0 · 端侧全双工全模态」，署名蔡天驰、面壁智能·多模态大模型实验室 [1:39:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5990)。


### C3 回翻：本地盒子与隐私

收尾回到 C3 的三端场景页，用三栏再次收束移动端、PC 端和边缘端 [1:41:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6090)。

![C3 三端场景（收尾回翻）：基于 LES 2.0 同时覆盖移动端（手机 12 GB / 平板 16 GB）、PC 端（16 GB 及以上）与边缘端（具身）](images/frame-6087.png)

答疑里的隐私问题落在这张页上：让一个随时在线的摄像头连着云端模型，不少用户有顾虑；做成陪伴式设备时，本地放一个小盒子加一块屏幕就能跑，完全属于自己 [1:41:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6084)。讲者把形态和隐私分开说：这个形态一定会走向未来，模型部署在自己的电脑上就不会有这个顾虑，贾维斯也是钢铁侠自己的。
