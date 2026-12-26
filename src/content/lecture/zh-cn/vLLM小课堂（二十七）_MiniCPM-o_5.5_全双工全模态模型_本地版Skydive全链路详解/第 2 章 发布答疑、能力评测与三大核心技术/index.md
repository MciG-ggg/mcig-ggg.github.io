---
title: 第 2 章 发布答疑、能力评测与三大核心技术
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 开源节奏、前后台工具调用、35B-A3B 结构与 A7 评测分数，以及 OmniAgent-Flow / DuFlex / LES 2.0 三根支柱。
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

## 第 2 章 发布答疑、能力评测与三大核心技术

演示播完，共享窗口停在片尾页「MiniCPM-o 5.5 与你一起探索、学习、协作」上 [10:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=631)。
讲者直接开始读直播间的弹幕提问。
这十余分钟的答疑覆盖开源时间、工具调用谁来做、主动提醒与声音克隆、模型构成与端侧部署、与 Skydive 的关系，以及 1 秒 trunk 的时延和嘈杂环境下的鲁棒性。
问题太多，讲者中途叫停答疑先翻幻灯片 [21:55](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1315)，之后依次是 A6 实拍场景页、A7 能力评测表、A8 三大核心技术页。

### 开源时间与「前店后场」的运行时分工

开源时间「会很快」：本来预期下周就开源，目前在整理文档和相关信息 [10:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=645)。
希望开源时技术报告一起放出，报告整理还要一点时间，请大家耐心等待 [11:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=664)。
当前主要的收尾工作是文档和信息的整理 [10:55](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=655)。
讲者也留了余地：下周是原来的预期，具体也看情况 [10:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=652)。
开源之前，大家已经可以通过 API 调用这个模型，直接体验 [11:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=672)。

工具调用由谁执行，讲者称之为一个比较好的问题 [11:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=692)。
回答是：MiniCPM-o 5.5 在前台做交互，判断需要工具时把任务发给后台，再拿回结果回到前台 [11:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=696)。
后台返回的结果会还原回前台，由前台继续和用户对话 [11:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=712)。
对模型的期待是一个前台交互式模型，一直在前台和用户交互 [11:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=705)。

> 有点像是前店后场，或者说像奶茶店一样。[12:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=722)

奶茶店的前台一直陪用户点餐、聊天 [12:06](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=726)。
点餐、发任务、聊天，这些都由前台这个模型来交互 [12:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=731)。
遇到联网、工具调用这类复杂的活 [12:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=743)，前台把任务发出去，连接后台进行调用。
后台工具调用是什么形态，完全可以随意配置 [12:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=754)：

- 超大模型 [12:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=762)；
- 纯规则的工具 API 接口 [12:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=766)；
- 本地一起跑的小模型 [12:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=771)。

选哪种看实际场景和效果 [12:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=776)。
演示里的扫地机器人走的是同一条路径——前台看到后调用扫地机器人的云端接口 [13:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=795)。

前台不按任务复杂度分流：顺手能答的问题模型自己就答了 [16:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=994)。
何时把任务放给后台，与 system prompt 关系很大 [16:55](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1015)。

### 主动提醒、声音克隆与模型构成

主动提醒和声音克隆都支持 [13:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=808)。
主动提醒是 2026 年 2 月 MiniCPM-o 4.5 起就有的特色能力 [13:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=813)。
它也是做全双工的动机之一：期待模型像真人一样交互，全程在线地陪伴、提醒用户，不必等用户点了按钮才处理一下 [13:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=827)。
讲者的原话是：模型必须全程在线，能够陪伴大家、提醒大家 [14:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=842)。

声音克隆的用法是提供一个参考音色文件，把音色换掉 [14:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=847)。
线上 API 方向会比较谨慎，是否在 API 里提供还没定；开源之后大家自己可以玩 [14:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=862)。
讲者对开源自玩的说法是「还好」，门槛不高 [14:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=874)。

模型有 reasoning，但在交互过程里把 reasoning 当作后台的一部分 [14:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=893)。
参数量是 35B-A3B，指的是 LM 主干 [15:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=907)。
其余模块都延续前代的技术路线 [15:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=919)：

- 音频输入（ASR / APM）没有变 [15:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=925)；
- ViT / VPM 与 MiniCPM-V 4.7 一致 [15:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=928)；
- TTS（Token2Wav）稍作调整 [15:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=932)。
讲者说这条技术路线一直保持得比较好 [15:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=945)。

> [!NOTE]
> 35B-A3B 只描述语言主干；5.5 还带着 ViT、APM、TTS / Token2Wav 这些模块，讨论端侧内存和时延时要把它们一起算进去。

端侧部署的伏笔：2026 年 10 月，随 MiniCPM-V 4.7 做出的 LES 1.0 让 35B-A3B 在手机上跑得比较流畅 [15:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=954)。
LES 2.0 则让 MiniCPM-o 5.5 实时跑在移动端设备上 [16:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=968)。
现场展示用的是 iPad，iPhone 也能上 [16:14](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=974)。

### 与 Skydive 的关系：研发期互不知，路线略有差别

讲者转述 Skydive 玩家社区的玩法：直接去玩原神深渊过不了 [16:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1018)。
在提示词里写清怎么切角色、怎么打元素反应，就能把深渊打通关 [17:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1028)。
讲者说「我们应该还没有试」，让大家后面试试 [17:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1042)。
不少同学用出来的效果已经超出他们的预期，玩得非常溜 [17:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1048)。

> 在我们研发期，包括 Skydive 研发期，我们互相是不知道的。[17:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1073)

双方都认为全双工全模态是好的方向 [17:59](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1079)。
大家都在盲区里各做各的，没法说谁复刻谁 [18:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1090)。
Skydive 前几天才出来，三五天就复刻一个模型做不出来；模型立项很早，训练学习要走很长的过程 [18:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1103)。
讲者是在参加活动时听姚远老师最后提到 Skydive，才发现这边正好能做完全一样的事，比如切水果 [18:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1116)。

两边的目标近似：让模型全天候实时在线陪伴用户 [18:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1134)。
做出来的效果可能也近似，路线还略有差别 [19:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1140)。
讲者也承认，路线上的差别今天讲起来可能有点复杂 [19:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1147)。
视频可以按更高频输入，音频则仍是 1 秒一个 trunk [19:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1152)。

### 1 秒 trunk 的时延与嘈杂环境下的主用户识别

延迟大概 1 秒，可能 1 秒多一点 [19:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1170)。
1 秒的内容说完给到模型，模型几百毫秒就反应回来，开始响应 [19:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1173)。

多人聊天的嘈杂环境下仍然鲁棒，讲者分两点回答 [19:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1187)：

### A6 实拍场景页：探索、学习、协作

共享窗口切到 A6「MiniCPM-o 5.5 实时多模态交互 — 与你一起探索、学习、协作」[20:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1208)。
一页实拍场景拼图，把「探索 / 学习 / 协作」三类日常交互放进真实拍摄的镜头里。
标题和演示片尾页用的是同一组词：与你一起探索、学习、协作。
讲者一边在这页停留、一边想找一段多人场景的 demo 视频快速播一下 [20:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1210)。
下面要说的递书打断、三人同聊就发生在这页停留期间 [20:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1216)。
弹幕问不完，讲者把答疑截住：现在问题实在太多，等讲完再回答 [21:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1311)。

- 模型会识别谁是我的主要用户，不会所有人都响应；例如别人递一本书过来，相当于别人来打断，它照样能识别并处理、[20:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1220)。
- 判断主要用户没有显式声纹，讲者认为这类东西在模型内部建模 [20:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1237)。新出现的人物和场景被当成「另一个人的角色」。用规则建模很容易在复杂场景里失效。

多人同时对话的例子：三个人一起聊，两个人提问题，第三个人也一直在听、在回复 [21:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1288)。
模型并不区分「只回复某个人」，所以场景会非常多 [21:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1298)。

### A7 能力评测：开源最强全双工全模态能力

A7 分三栏，标题「能力评测：开源最强全双工全模态能力」[21:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1317)。
讲者先说，刚才已经给大家 show 过 demo 的效果 [22:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1321)。
整体的工具调用能力应该还是不错的 [22:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1327)。
第一栏是基础能力雷达，对照 Qwen3.5-Omni-Flash 与 Gemini 3.5 Flash-Lite。
雷达维度共十个：GPQA Diamond、AIME26 (8 avg@16)、Daily-Omni、Video-MME-v2、VoiceBench、MMAU、Seed-TTS-Eval EN WER↓、VStyle EN、MMMU-Pro、MATH-Vision。
后两栏是双工交互与双工工具调用：

| 评测集 | 方向 | MiniCPM-o 5.5 | Gemini 4 Live | Doubao-Seed Realtime-1.0 | Qwen3.5-Omni-Flash-Realtime | GPT Live-1 |
|---|---|---|---|---|---|---|
| Omni-StreamingEval | 双工交互 | **75.1** | 48.5 | 61.5 | 38.4 | — |
| FDB v1.5 | 双工交互 | **88.3** | 49.3 | 70.2 | 39.3 | — |
| OmniLiveAct | 双工工具调用 · 智能体 | **37.0** | 6.3 | 3.7 | 2.3 | N/A |
| τ-Voice | 语音工具调用 | **87.7** | 37.9 | 75.6 | 44.4 | 81.7 |

完整榜单会随模型开源一起放出 [22:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1330)。
讲者强调，宣称 SOTA 是严谨做过实验的 [22:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1335)。
对大家来说数字不用太关心 [22:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1342)。
真正要看的是三件事：原生工具调用这套逻辑、全双工交互怎么做、2.0 版本怎么在本地部署 [22:27](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1347)。

![A7 能力评测页：Omni-StreamingEval 75.1、FDB v1.5 88.3、OmniLiveAct 37.0、τ-Voice 87.7，以及与 Gemini 4 Live、Doubao-Seed Realtime-1.0 等对手的对照](images/frame-1317.png)

### A8 核心技术：三张卡片与 Omni-Flow 的来路

A8「核心技术：持续引领行业与生态」用三张卡片列出全片的三根支柱 [22:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1337)。

| 卡片 | 难点 | 做法 |
|---|---|---|
| OmniAgent-Flow · 全双工原生工具调用 | 毫秒级对话与秒级工具冲突 | 框架原生包含看听说、思考与工具；早期充分训练，思考、工具与看听说深度融合；时分复用优先语音，跨时间片调工具 |
| DuFlex · 可定制全双工交互 | 纯语音问答难适配多元场景 | 配置观察重点、开口或静默与行动方式；前后台异步协同、共享记忆，随时改口 |
| LES 2.0 · 移动端本地实时推理 | 边说边看听，MoE 闪存加载与算力受限 | 专家预读扩展至 Prefill，分层剪枝减少闪存读取；精度感知混合量化，NPU / GPU 异构协同 |

![A8 核心技术页：OmniAgent-Flow（全双工原生工具调用）、DuFlex（可定制全双工交互）、LES 2.0（移动端本地实时推理）三张卡片各列难点与做法](images/frame-1339.png)

讲者顺着第一张卡片讲了 OmniAgent-Flow 的来路。
年初提出的 Omni-Flow 是没有中间 agent 的全双工交互 [22:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1362)。
内外部都反馈：这种像人一样做事的模型，把 IO 输出拆成每一秒之后，大规模推理怎么做、大规模工具调用怎么做、怎么让其他工作接进来 [22:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1377)。

做法是在原来的 Omni-Flow 交互流程里加了一对输出与输入 [23:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1408)。
输出侧：模型判断用户的问题需要调工具时，发起一个 sub agent / agent 逻辑 [23:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1414)。
放出去之后可以调更大的模型、调工具，拿到推理结果 [23:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1427)。
输入侧：推理完成后，模型在一个窗口内把结果回收回来 [23:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1436)。
模型据此理解刚才整套逻辑里用户的问题该怎样回答、怎样执行 [24:06](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1446)。

像是在原有的全双工逻辑里加了一个 IO 的部分 [24:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1455)。
这对 IO 把「模型主体的前台」和「后台」明显拆开 [24:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1462)。
有了这样一个 agent，整个交互流程也要做一个大的改变 [24:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1475)。
讲者说三张卡片里先把前两个讲明白 [24:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1483)。
他自嘲：这么说，大家可能已经有点迷糊了 [24:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1487)。
