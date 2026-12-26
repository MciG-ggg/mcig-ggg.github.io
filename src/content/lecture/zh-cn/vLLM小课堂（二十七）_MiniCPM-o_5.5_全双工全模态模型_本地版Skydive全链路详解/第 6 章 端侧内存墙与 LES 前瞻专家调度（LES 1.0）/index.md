---
title: 第 6 章 端侧内存墙与 LES 前瞻专家调度（LES 1.0）
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 12 GB 设备内存里的 MoE 账本、耗时落在两次同步之间，以及复用下一层 Router 做预读的 LES 1.0（命中率与消融）。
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

## 第 6 章 端侧内存墙与 LES 前瞻专家调度（LES 1.0）

### C1「Omni 高效推理」：让全双工实时流式跑在端侧

第三套幻灯片《Omni 高效推理》是浅蓝白底，标题页署名蔡天驰（面壁智能·多模态大模型实验室·算法研究员），副题写着「TECH DAY 2026 · 技术分论坛 · 极致计算｜让全模态、全双工、实时流式于端侧触手可及」。

前两套分别讲产品与 OmniAgent-Flow 框架，这一套切换成推理视角：同一个 35B-A3B 的全双工模型，怎么在手机、平板这类端侧设备上做到边听、边看、边说。讲者把定位讲得很直白：端侧推理是面壁长期在做的部分，这一段偏推理优化，模型本身的细节回到前面几套页里答疑。[1:19:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4743)

### C2 三年三代：智能密度逐级攀升

C2 页把端侧模型排成三年三代：2024 年 MiniCPM-Llama3-V 2.5，8B dense，在 iPad 上首次真机演示；2025 年 MiniCPM-V 4.0，参数规模减半到 4B，落到 iPhone；2026 年 MiniCPM-V 4.7，35B-A3B MoE，在手机上跑起来，支撑它的是 LES 1.0。[1:20:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4803)

讲者口述的动因：面壁一直侧重端侧，但 dense 模型受限于内存，参数规模没法无限扩张。[1:20:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4824)

于是 10 月初做 LES 1.0，让 35B-A3B 这种稀疏模型在手机上「聊起来」；到 12 月 23 号，再把 MiniCPM-o 5.5 放到端侧设备上。[1:19:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4759)

三代连起来看，参数总量走了个回头路：8B → 4B → 35B-A3B。总量回升，但每个 token 只激活其中一小撮专家，靠 MoE 把智能密度抬上去，常驻内存则压在小设备装得下的范围里。

![C2「三年三代」：2024 年 MiniCPM-Llama3-V 2.5（8B，iPad）→ 2025 年 MiniCPM-V 4.0（4B，iPhone）→ 2026 年 MiniCPM-V 4.7（35B-A3B MoE，手机）](images/frame-4780.png)

代价是内存账更难算：V4.7 的 LM 主干已经是 35B-A3B，而 5.5 又比 V4.7 多了 ViT、APM、TTS、Token2Wav 等模块，同一块设备内存要装下更多东西，约束只会更紧。

### D1 LES 前瞻专家调度：内存受限条件下的 MoE 端侧推理

D 套是深色 Keynote《LES 前瞻专家调度》，封面署名蔡天驰，日期 2026.12.10。讲者说 1.0 默认大家听过或用过，没听过就快速过一遍。[1:21:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4865)

副标题就是母题：内存受限条件下的 MoE 端侧推理。MoE 在服务器上是为了省算力，到端侧先要回答「装不装得下」，再回答「读不读得过来」。

### D2 有多少内存，才有多少智能？

D2 把一台 12 GB 设备的内存拆成固定预算：系统与常驻服务约 5 GB，KV cache 约 2 GB，真正能拿来放模型权重的只有约 5 GB；单个 App 的内存上限约 7 GB，超出就被系统终止。[1:22:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4923)

| 12 GB 设备的内存账 | 占用 |
|---|---|
| 系统与常驻服务 | 约 5 GB |
| KV cache | 约 2 GB |
| 可放权重 | 约 5 GB |
| 单个 App 内存上限 | 约 7 GB（超出即被系统终止） |
| dense 模型所需合计 | 约 20 GB |

按 dense 方式放权重，需要合计约 20 GB，远远越过这条线。这条线由模型结构决定，调度绕不开——想留在设备上，只能换模型结构，或者换权重的存放方式。

### D3 MoE 原本为省算力，在端侧它省的是内存

MoE 的常规叙事是省算力：每个 token 只激活一小部分专家。端侧把这层意义翻过来——权重放在 SSD 上，内存里只留一小部分常驻，省下来的是内存。讲者的说法是把 MoE 模型放进小内存，把大头的专家放到 SSD。[1:22:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4930)

这个思路在今年年中已经有很多工作提出，创新本身不多；所有人都卡在同一个问题上：专家放到 SSD 里按需调度，跑起来仍然很慢。[1:22:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4940)

| D3 的权重账目 | 数字 |
|---|---|
| 常驻内存权重（注意力、词表、Router） | 2.2 B |
| SSD 上的专家权重 | 32.2 B |
| 专家总数 | 10,240 个 = 40 层 × 每层 256 个 |
| 专家占全部参数 | 93.6% |
| 每 token 实际用到 | 320 个（8 个 × 40 层），占 3.1% |
| 内存占用 | 降到原来的 1/15 |

93.6% 的参数放在 SSD 上，每个 token 只用到 3.1%，内存占用降到原来的 1/15。内存问题解决了，代价整体转移到读取。

### D4 内存省下来了，吞吐还撑不起交互

直接把专家放 SSD 上按需读取，只有 2–3 tok/s。讲者的目标很具体：希望做到 15 tok/s 这样一个可用的级别。[1:22:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4960)

> 你直接调进去，它只有两三个 token，但我们希望它能达到 15 token，这样一个可用的级别。

内存峰值已经压到 3 GB（此前方案需要 21.7 GB），但 iPhone 实测只有 2–3 tok/s：一句一百个 token 的回复，要等半分钟。内存装得下，交互撑不起，瓶颈从内存转到 I/O。

![D 页「内存装得下，吞吐不足以支撑交互」：内存峰值 3 GB，iPhone 实测解码只有 2–3 tok/s，瓶颈从内存转到 I/O](images/frame-4950.png)

### D5 算力不是瓶颈，耗时落在两次同步之间

单 token 耗时 300 ms，其中计算只占 50 ms，其余 250 ms 都在等。把 300 ms 拆开来看：

$$300\ \text{ms} = 50\ \text{ms（计算）} + 250\ \text{ms（等待）}$$

放大一层，就能看到等待来自哪里。一层里 GPU 与 CPU 交替五步：

1. GPU 选出该层要用的 8 个专家；
2. CPU 回读专家 id，确定槽位；
3. SSD 把该专家的三段权重一次读入；
4. CPU 写回 slot_ids；
5. GPU 按槽位号取权重相乘。

每一步都要等上一步的产物：GPU 等 CPU 给的槽位，CPU 等 SSD 的读取。单个 token 走 40 层，每层两次同步，就是 80 次同步。[1:22:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4971)

### D6 读取没有提前，只是不再占时间

页标题这句话是整份 LES 1.0 的题眼：既然算力只占 50 ms，就把读取塞进计算里——算第 L 层的同时，把第 L+1 层要用的专家权重提前搬进来，让预读与当前层计算重叠。[1:23:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4984)

读取的总字节数没变，变的是它不再站在关键路径上。要做到这一点，得在第 L 层还在算的时候就知道第 L+1 层要用哪些专家。

### D7 窗口只够读，读不完一层专家

窗口很窄：一层计算窗口 25 ms，只够从 SSD 读进 8 个专家；要把一层全部 256 个专家读完，需要几十毫秒。窗口宽度由这一层计算多久决定，不随读取速度变化，能盖住的只是一层专家的极小一部分。[1:23:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5000)

以 35B-A3B 为例，每层 256 个专家，预取窗口里能提前取的只有 8 个。想靠「把下一层整层搬进来」掩盖读取，带宽和时间都不允许。

### D8 要读的专家，由下一层才算得出来

更麻烦的是时间上的互斥。一层的计算链是：第 $l$ 层 Attention 算出隐状态，交给 Router（0.52 M 参数），Router 选中该层的专家（25.2 M 参数），再进入第 $l+1$ 层。[1:23:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5017)

第 $l+1$ 层的输入此刻还不存在，要等第 $l$ 层算完才产生；而下一层专家的名单，要等这份输入送进 Router 才定下来。名单产生的时刻，正是读取必须结束的时刻——想在本层计算期间读完下一层专家，就必须在本层算完之前先知道下一层选谁。[1:23:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5026)

### D9 复用下一层 Router，预读候选专家向量

LES 的解法直接绕开这个互斥：不等第 $l+1$ 层的输入，拿第 $l$ 层的输入提前问一次第 $l+1$ 层的 Router，得到一个候选专家集合，再按这个集合异步预读权重。[1:24:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5041)

本层还在算，下一层的权重已经在路上。预测之所以比较准，靠的是残差连接让相邻层的隐状态足够接近，用本层输入猜下一层输入，猜错的不多。[1:24:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5052)

Router 的代价也小。单层 Router 只有 0.52 M 参数，被选中的专家约 25.2 M，Router 约为专家计算的 2%；一层专家计算才 1 ms 多一点，Router 比 1 ms 还小两个数量级。[1:24:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5060)

预测只用于数据搬运：第 $l+1$ 层仍由真实 Router 决议，命中即用，未命中就按需补读或还原；miss 已经很少。[1:24:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5080)

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 860 320" width="100%" role="img" aria-label="LES 前瞻专家调度示意图">
<defs><marker id="les-arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="currentColor"/></marker></defs>
<g stroke="currentColor" stroke-width="1.6" fill="none" font-family="inherit">
<rect x="10" y="140" width="176" height="56" rx="6"/>
<text x="98" y="165" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">第 l 层输入 h_l</text>
<text x="98" y="183" text-anchor="middle" font-size="12" fill="currentColor" stroke="none">（残差提前近似）</text>
<rect x="220" y="30" width="340" height="58" rx="6"/>
<text x="390" y="55" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">第 l 层计算：Attention → Router</text>
<text x="390" y="74" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">→ 选中专家（25.2 M）</text>
<rect x="580" y="30" width="270" height="58" rx="6"/>
<text x="715" y="54" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">命中率：top-8 约 80%</text>
<text x="715" y="74" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">top-16 约 96%（读取量翻倍）</text>
<rect x="220" y="134" width="340" height="62" rx="6"/>
<text x="390" y="158" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">复用下一层 Router（0.52 M）</text>
<text x="390" y="178" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">用本层输入提前问一次 → 候选专家集合</text>
<rect x="580" y="134" width="270" height="62" rx="6"/>
<text x="715" y="158" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">异步预读专家权重</text>
<text x="715" y="178" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">SSD → 内存（与本层计算重叠）</text>
<rect x="220" y="236" width="630" height="58" rx="6"/>
<text x="535" y="260" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">第 l+1 层：真实 Router 决议 → 命中即用，未命中按需补读</text>
<text x="535" y="280" text-anchor="middle" font-size="12" fill="currentColor" stroke="none">预读只决定「何时搬数据」，真路径决定输出，结果不变</text>
<path d="M186,158 L203,158 L203,59 L220,59" marker-end="url(#les-arrow)"/>
<line x1="186" y1="172" x2="220" y2="172" marker-end="url(#les-arrow)"/>
<line x1="560" y1="165" x2="580" y2="165" marker-end="url(#les-arrow)"/>
<line x1="715" y1="196" x2="715" y2="236" marker-end="url(#les-arrow)"/>
<line x1="390" y1="196" x2="390" y2="236" marker-end="url(#les-arrow)"/>
<text x="655" y="118" text-anchor="middle" font-size="12" fill="currentColor" stroke="none">预读与当前层计算同时进行</text>
</g>
</svg>

### D10 残差提前近似，Router 成本可忽略

提前问 Router 需要的只是下一层输入的近似。第 $l+1$ 层输入还拿不到，就用第 $l$ 层的隐状态加一个残差增量代替：

$$h_{l+1} \approx h_l + \Delta$$

这个近似只服务于「什么时候搬数据」；第 $l+1$ 层真正用哪些专家、算出什么，仍由真实 Router 决定。选错了就按真实路由重算，因此输出保持不变。[1:24:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5083)

所以这项优化落在调度层：它改变的是权重抵达内存的时机，不改模型语义。

讲者强调这整块是 training-free 的：不改权重，也不重训，后续会提 PR。[1:25:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5134)

### D11 命中分析：top-8 约 80%，top-16 约 96%

候选专家取多少，是命中率与读取量之间的直接权衡：取 top-8 命中约 80%，代价是读 8 个专家；扩到 top-16 命中约 96%，读取量翻倍。

多读一倍权重，换来的命中率提升只有约 16 个百分点，读取窗口内能装下的总字节数却是固定的。默认取 top-8，读取量只有 top-16 的一半，命中率仍有约八成。

命中率决定有多少专家要临时补读：miss 的专家仍走按需读取，只是不再享受「提前到达」；多读一倍权重的代价，则直接落在每层 25 ms 的计算窗口里。

![命中分析：预读候选 top-8 命中约 80%，扩到 top-16 命中约 96%，代价是读取量翻倍](images/frame-5090.png)

### D12 消融实验：逐项叠加，两端均越过可用线

D12 给出逐项叠加的消融表，两列都是 decode 吞吐（tok/s），左列 iPhone 18 Pro Max，右列 iPad Pro M4，每加一项优化就往上抬一档。[1:25:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5100)

| 配置（逐项叠加） | iPhone 18 Pro Max | iPad Pro M4 | 相对基准 |
|---|---|---|---|
| 基准 · 按需读取 | 3.38 | 2.97 | 1.00× |
| + 前瞻调度 | 6.57 | 6.22 | 1.94× / 2.09× |
| + 调度与加载优化 | 11.34 | 9.81 | 3.36× / 3.30× |
| + 分层量化 | 17.16 | 14.92 | 5.08× / 5.02× |
| + 投机解码 | 20.51 | 17.39 | 6.07× / 5.86× |

单是前瞻调度就把 3.38 / 2.97 抬到 6.57 / 6.22，接近 2 倍；加上调度与加载优化到 11.34 / 9.81；叠分层量化到 17.16 / 14.92；最后加投机解码到 20.51 / 17.39，相对基准 6.07× / 5.86×，两端都越过可用线。

![消融实验：按需读取 3.38/2.97 tok/s，逐项叠加到投机解码 20.51/17.39 tok/s（6.07× / 5.86×），iPhone 与 iPad 两端均越过可用线](images/frame-5100.png)

> [!NOTE]
> 表里的 iPad Pro M4 指苹果平板 M4 芯片；后文 MiniMax 的 M4 是另一个模型，同名不同物。

1.0 在 10 月初做出，11 月开源，速度从两三个 token 每秒做到 15+ tok/s，配套手段还包括专家重排与分级量化。[1:25:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5105)

讲者的定位是「这个东西比较普世」：1.0 的时间点在 10 月初，之后 MiniMax 等团队也有跟进，MiniMax 的 M4 把前瞻调度用到了 KV 上。[1:25:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5145)
