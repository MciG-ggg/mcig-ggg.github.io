---
title: vLLM小课堂（二十七）：MiniCPM-o 5.5, 震惊到眩晕瘫坐，史上最强全双工全模态模型，本地版skydive全链路详解
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课外, vLLM小课堂]
description: MiniCPM-o 5.5 的能力与背后技术：全双工全模态现场演示、Omni-Flow 到 OmniAgent-Flow 的交互框架与 AgentBus 前后台协作、LES 1.0 前瞻专家调度、LES 2.0 全链路端侧推理优化。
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

MiniCPM-o 5.5 要回答的问题是：模型能不能像人一样，边听边看边说，同时思考、调用工具，并且整套东西跑在手机和平板上。这篇讲义围绕这个模型的**能力**和**背后的技术**展开：先看全双工全模态解决了什么、现场演示做到了什么，再拆 Omni-Flow / OmniAgent-Flow / AgentBus 的框架设计，最后是让 35B-A3B MoE 在端侧实时跑起来的 LES 1.0 与 LES 2.0。

- 为什么做全双工全模态：智能溢出与三条要求 — 抽象世界已被解透而真实生活没有，多模态组合与时间逻辑，贾维斯的三条要求；MiniCPM-o 5.5 的定位与 35B-A3B 构成
- 现场演示：模型能做什么 — 书店查书与主动提醒、英语陪练读懂伸懒腰、番茄钟改 UI；游戏搭子、睡前管家、点菜帮手三场景；Skydive 与 GPT-Live 合二为一
- 模型侧的三大内核：Omni-Flow 与 OmniAgent-Flow — 多模态五阶段演进、同一条时间轴的全双工流、跨时间片工具调用、语音优先与异步回收；评测分数
- 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus — 前台持续交互、后台并行执行；AgentBus 消息类型、共享 KV、长任务；功耗量级与社区实测
- 端侧内存墙与 LES 1.0 前瞻专家调度 — 12 GB 设备里的 MoE 账本、耗时落在两次同步之间、复用下一层 Router 预读、命中率与消融
- LES 2.0：全链路推理优化与三端部署 — 四层流水线、P/D 两阶段预读、多级缓存、层间并行、剪枝、算子重构、NPU/GPU 异构与 iPad 原型

## 为什么做全双工全模态：智能溢出与三条要求

A1 页先给一句断言：「LLM 的成功，可能已经溢出了大部分人类需求」[0:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=35)。三组数字支撑这句话：1860–2025 年人类累计解决 119 个被命名的开放数学问题；2026 年截至 11 月，AI 辅助下直接解决 149 个，累计到 333 个；45 个前沿科学研究测试中，AI 都找到了超越人类的最佳方法。模型能力越过了大部分日常需求的线，但「智能溢出」没有落到普通人的工作和生活里 [1:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=80)。

差距来自真实生活的两个特征 [1:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=98)：

1. **多模态组合**：人看到的东西、触碰的事物、能用的工具由多种模态拼成，这才是人能真实感觉到的东西 [2:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=124)。
2. **时间逻辑**：生活里的内容不会提前录好、连续发生，而是在时间推移中一边发生一边被处理 [2:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=137)。

纯文字抽象世界已经解决得不错，数学问题本身就是纯抽象概念 [1:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=105)。要走出来，视觉、听觉、语音就得缺一不可，交互还得沿同一条时间轴持续进行。

A3 把目标写成「人人都想要一个贾维斯」[3:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=184)，并拆成三条要求：随时存在、持续感知；掌握你的全部上下文，不用你替他翻译世界；在工作和生活里给出流畅、有默契的配合。A4 用「预测未来最好的办法，就是亲手把它实现出来」承转 [3:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=212)。

### MiniCPM-o 5.5 的定位与版本线

A5 标题页给出定位「全球首个原生全双工全模态智能体模型」，主标语 **边听边看边说｜边思考边行动**，三个标签：全双工原生工具调用、100B 以下全模态 SOTA、移动端本地实时交互 [4:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=245)。

![A5 主视觉页：MiniCPM-o 5.5「边听边看边说｜边思考边行动」，以及全双工原生工具调用、100B 以下全模态 SOTA、移动端本地实时交互三个标签](images/frame-213.png)

| 版本 | 时间 | 定位 |
|---|---|---|
| MiniCPM-o 2.6 | 2025 年 1 月 | 半双工全模态模型；当时市面上只有 GPT-4o 和面壁自己的全模态模型 [3:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=233) |
| MiniCPM-o 4.5 | 2026 年 2 月 | 全球首个原生全双工全模态模型 [4:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=253) |
| MiniCPM-o 5.5 | 2026 年 12 月 | 把模型、智能体、工具调用、本地化部署一起大改版 [4:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=263) |

2.6 到 4.5 解决的是「能不能原生全双工」，5.5 在这个底子上补「边思考边行动」、工具调用与端侧部署。

语言主干是 35B-A3B MoE，其余模块延续前代：音频输入 ASR / APM 未变，ViT / VPM 与 MiniCPM-V 4.7 一致，TTS（Token2Wav）稍作调整 [15:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=907)、[15:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=919)、[15:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=928)、[15:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=932)。

> [!NOTE]
> 35B-A3B 只描述语言主干；5.5 还带着 ViT、APM、TTS / Token2Wav 这些模块，讨论端侧内存和时延时要把它们一起算进去。

端侧伏笔：2026 年 10 月随 MiniCPM-V 4.7 做出的 LES 1.0 让 35B-A3B 在手机上跑得比较流畅 [15:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=954)，LES 2.0 则让 MiniCPM-o 5.5 实时跑在移动端设备上 [16:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=968)；现场用的是 iPad，iPhone 也能上 [16:14](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=974)。

## 现场演示：模型能做什么

### 三段 12 月 23 日现场实录

**书店「小钢炮」：持续看听 + 记住任务 + 主动开口**。用户让它看看书架，再查《我与地坛》和《人间草木》讲什么 [5:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=356)。模型认出两本书并分别介绍内容 [6:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=405)；用户听到一半说「我大概清楚了，不用说了」，模型立刻停下换下一本 [6:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=418)；用户交代「看到纪念品记得提醒我」，镜头扫到书架下的布袋，模型主动说「我看到了」[7:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=442)。一句口头约定挂在时间长轴上，由模型自己决定何时开口，不需要用户再问一遍。

**英语陪练：从动作读意思，离开回来接得上**。老师问今天学的单词，学生想起 commute 和 trade off，最后一个想不起来，人往后伸了个懒腰；模型读懂这个动作，直接补出「这个单词是 stretch，就是伸懒腰的意思」[7:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=470)。中途两人走开拿水，回来时模型主动接上「你回来了，我们继续用这些单词造句吧」[8:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=513)。动作理解、语音交互、上下文连续在同一段对话里完成。

**动态 UI 生成与修改 + 智能家居**。用户口述「想做一个专注计时的 app」，模型给出番茄钟计时 + 任务清单 + 数据统计的方案并直接生成界面 [8:39](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=519)。同事嫌颜色淡，两人商量背景改黑、圆环改绿蓝、做赛博朋克风格，模型一次改完，回「赛博朋克风格的番茄钟主界面也改好了」[9:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=582)。

![演示「番茄钟改版」：模型按要求改出黑底、霓虹光纹和绿蓝渐变圆环的赛博朋克界面，字幕注明「赛博朋克风格的番茄钟主界面也改好了」](images/frame-578.png)

同段视频后半是智能家居：交代「看到地上有垃圾就提醒扫地机器人过来打扫」，模型调云端接口让机器人去清扫 [9:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=597)；用户说「朋友一会过来，看到他向他挥挥手」，模型随后主动感知来客 [10:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=613)。

### 三场景：三种能力组合

A9 把「游戏搭子 / 睡前管家 / 点菜帮手」并排，每栏标注一组能力 [24:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1492)。

![A9 三场景页：游戏搭子（动态视觉 + 快速工具调用）、睡前管家（物体定位 + 动态 UI 交互）、点菜帮手（原生记忆 + 智能 UI 交互）](images/frame-1707.png)

| 场景 | 能力组合 | 演示要点 |
|---|---|---|
| 游戏搭子 | 动态视觉 + 快速工具调用 | 语音切水果，中途连续改口 [25:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1515)、[25:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1522)、[25:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1542)、[25:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1556) |
| 睡前管家 | 物体定位 + 动态 UI 交互 | 指出电视、窗户、地毯，并给例句「I like to sit on the carpet and read before bed.」[26:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1591)、[26:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1596)、[26:49](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1609) |
| 点菜帮手 | 原生记忆 + 智能 UI 交互 | 不吃生食、不喝酒、预算 50 美元；推荐炸鱿鱼 21 美元、蟹饼 28 美元 [27:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1631)、[27:21](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1641)；点两道菜共 27 美元，剩 23 美元只够炸鱿鱼 [27:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1661)、[28:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1680)、[28:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1704)、[28:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1715) |

切水果由模型自己调工具完成，前台在视频流不停的情况下接住每一句改口 [25:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1558)。点菜场景把预算、忌口、已点菜品跨多轮追问记住，靠的是原生记忆而不是规则表。

演示之后的问答补了几条能力边界：模型是视觉模型，识别本质是 2D 图片，没有原生 3D 识别 [29:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1794)；主用户与声纹由 ASR 部分从多模态信息里训练得到，不是显式规则 [30:27](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1827)；端侧是长期 session 的持续交互，不是攒一批问题再发一次 request-response [37:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2277)、[38:09](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2289)、[38:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2305)。

### 合二为一：执行人与交互前台

A10 页把结论写成一条公式：**SkyDive + GPT-Live-1.2 → 端侧设备**。Skydive 是「执行人」，用 computer use 执行命令，里面没有回答与汇报 [39:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2351)；GPT-Live 是「交互面」，陪人聊天、汇报看到了什么做了什么 [39:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2364)；两者模态分开。MiniCPM-o 5.5 把两者统一：前台模型对话、回答 [39:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2382)，同时通过工具 / agent 执行命令并拿回结果 [39:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2390)。

![A10「合二为一」：SkyDive 的执行能力与 GPT-Live-1.2 的交互能力合成端侧设备上的同一个模型](images/frame-2325.png)

这条路线与 Skydive 同向但独立：双方研发期互相不知道，都在盲区里各做各的 [17:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1073)、[18:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1090)；目标都是让模型全天候实时在线陪伴 [18:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1134)，差别在输入节奏：音频仍是每秒一个 trunk [19:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1152)。

## 模型侧的三大内核：Omni-Flow 与 OmniAgent-Flow

A8 用三张卡片把全片的三根支柱列出来 [22:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1337)：

![A8 核心技术页：OmniAgent-Flow（全双工原生工具调用）、DuFlex（可定制全双工交互）、LES 2.0（移动端本地实时推理）三张卡片各列难点与做法](images/frame-1339.png)

| 卡片 | 难点 | 做法 |
|---|---|---|
| OmniAgent-Flow · 全双工原生工具调用 | 毫秒级对话与秒级工具冲突 | 框架原生包含看听说、思考与工具；早期充分训练，思考、工具与看听说深度融合；时分复用优先语音，跨时间片调工具 |
| DuFlex · 可定制全双工交互 | 纯语音问答难适配多元场景 | 配置观察重点、开口或静默与行动方式；前后台异步协同、共享记忆，随时改口 |
| LES 2.0 · 移动端本地实时推理 | 边说边看听，MoE 闪存加载与算力受限 | 专家预读扩展至 Prefill，分层剪枝减少闪存读取；精度感知混合量化，NPU / GPU 异构协同 |

### 多模态能力演进：五个阶段

| 时间 | 阶段 | 代表模型 | 页面上的任务 |
| --- | --- | --- | --- |
| 2021 | 图文对齐 | CLIP | 按描述匹配小狗照片 |
| 2023 | 图像推理 | GPT-4V、LLaVA | 剪断绳子会发生什么 |
| 2024 | 视频理解 | Gemini 1.5 Pro、MiniCPM-V 2.6 | 黑车在前进还是倒车 |
| 2024–2025 | 实时视听对话 | GPT-4o、MiniCPM-o 2.6 | 看着学生讲几何题 |
| 2026.02 | 视听全双工 | MiniCPM-o 4.5 | 边讲边看白板上的新笔画 |

前四段共享同一工作方式：先有输入再有输出，靠「看一眼、答一句」的离线模式成立 [41:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2463)。最后一行考的是反过来：输出还在进行时，输入还能不能继续进来，模型话还没说完，画面里的新笔画已经被接收。讲者补充，全双工一定在训练后期引入，不可能在图片对齐还没做完时就开始训全双工 [59:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3545)。

### Omni-Flow：视听输入与语音输出在同一条时间轴

B3 页标题「如何让模型边看、边听、边说？」把 Omni-Flow 拆成三句话 [41:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2477)：

- **同一条时间轴**：视觉与听觉输入、语音输出排在同一条时间轴上。
- **说话时仍能看、能听**：上一句还在播，这一秒新出现的画面和声音已经接收。
- **决定此刻要不要开口**：可以安静，可以继续解说，也可以根据现场变化调整解说。

![B3 Omni-Flow 系统图：视听输入与语音输出放在同一条 0–7 s 时间轴上，说话时仍能看、能听，并自行决定此刻要不要开口。](images/frame-2473.png)

系统图分三段：左边 Multimodal Encoders 编码视听流，中间 Full-Duplex Omnimodal LLM（带 Multimodal System Prompt），右边并列三路语音解码 —— Streaming Flow Matching Decoder、Streaming Speech Token Decoder、Interleaved Speech Token Decoder。文字与语音 token 交给 TTS（token-to-wave）生成 wave 播放 [41:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2493)。

| | 半双工（轮次制） | 全双工（时间轴制） |
| --- | --- | --- |
| 输入与输出 | 先收完输入，再开始输出 | 同一条时间轴上，可以重叠 |
| 说话时 | 顾不上接收新信息 | 上一句还在播，这一秒的画面和声音照样进来 |
| 什么时候开口 | 由轮次决定 | 模型自己判断此刻要不要开口 |

半双工通常靠 VAD 判断人有没有说完再回应 [1:02:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3770)。倒水、敲门、拉小提琴这些声音没有人声，也没有「说完」的边界，半双工很难处理，只有全双工模型才能去听所有声音 [1:03:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3793)。

两段演示说明「决定此刻要不要开口」：**视听主动提醒**里，用户先说「空气炸锅叮了的话记得告诉我」，00:28 铃响，00:30 模型主动开口「注意，空气炸锅响铃啦」，用户全程没有再问 [42:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2570)。**伸懒腰**里，学生没有说话，只是动作换了，模型 00:21 主动说出单词 [1:05:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3900)。让模型开口的线索可以只是一个动作或一次声响，不一定是一句说出口的指令。

### OmniAgent-Flow：在交互流里多出任务的发起与回收

从 Omni-Flow 到 OmniAgent-Flow，多出来的是工具调用能力 [43:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2623)：

![B9「从 Omni-Flow 到 OmniAgent-Flow」：全双工原生工具调用、语音生成优先、跨时间片工具调用、返回结果异步利用四个要点。](images/frame-2613.png)

1. 全双工原生工具调用
2. 语音生成优先
3. 跨时间片工具调用
4. 返回结果异步利用

原本的 Omni-Flow 数据流里只有看、听、说；OmniAgent-Flow 在同一份流上多出两类事件：任务的发起、任务的回收 [43:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2634)。「原生」指的是位置——工具调用与看、听、说共用每秒的输出预算。

数据流里的约束决定了实现方式：

- **每秒输出预算有限**：每一秒仍要同时说话、理解画面与声音、跑 TTS，留给工具调用的额外空间不会无限 [44:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2651)。
- **一个请求分到多个时间片**：每秒只输出一点，多个时间片各自持续输出，拼成一个完整请求之后再发出、执行 [44:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2682)。
- **时间片优先给语音**：语音是当前与用户的交流，剩下的时间再做思考与工具 [45:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2728)。
- **结果异步回收**：工具结果走异步回收，不回插到正在说话的时间片里；前台在发请求、等结果期间继续交互、接收信息，不卡住 [45:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2702)。

| 时间片 | 语音 | 剩余预算 | 请求状态 |
| --- | --- | --- | --- |
| 第 1 秒 | 先说 | 写请求的第 1 段 | 未完成，不发出 |
| 第 2 秒 | 先说 | 写第 2 段 | 未完成，不发出 |
| …… | 先说 | 继续写 | 未完成，不发出 |
| 第 N 秒 | 先说 | 写最后一段 | 完整，发出并执行工具调用 |
| 之后若干秒 | 照常交互、接收输入 | —— | 结果异步返回、异步回收 |

这也解释了答疑里「思考超出一个时间片会不会被截断」：不会，第一秒没想完，第二个 trunk 接着上一段思考继续想，直到 agent 调用完成；每一秒在保证语音生成的同时留出额外空间给思考与 agent 调用 [1:09:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4159)。

这一层还把「行动」补在了全双工交互之上：4.5 做到边听边看边说，5.5 在同一秒里还能思考和行动。调用工具时模型判断问题需要外部能力，就发起一个 sub agent / agent 逻辑，放出后可以调更大的模型或调工具；推理完成后在一个窗口内回收结果，再理解用户的问题该怎么回答 [22:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1362)、[23:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1408)、[23:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1436)。

### 能力评测

A7 页给出四组双工评测的对照 [21:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1317)：

| 评测集 | 方向 | MiniCPM-o 5.5 | Gemini 4 Live | Doubao-Seed Realtime-1.0 | Qwen3.5-Omni-Flash-Realtime | GPT Live-1 |
|---|---|---|---|---|---|---|
| Omni-StreamingEval | 双工交互 | **75.1** | 48.5 | 61.5 | 38.4 | — |
| FDB v1.5 | 双工交互 | **88.3** | 49.3 | 70.2 | 39.3 | — |
| OmniLiveAct | 双工工具调用 · 智能体 | **37.0** | 6.3 | 3.7 | 2.3 | N/A |
| τ-Voice | 语音工具调用 | **87.7** | 37.9 | 75.6 | 44.4 | 81.7 |

![A7 能力评测页：Omni-StreamingEval 75.1、FDB v1.5 88.3、OmniLiveAct 37.0、τ-Voice 87.7，以及与 Gemini 4 Live、Doubao-Seed Realtime-1.0 等对手的对照](images/frame-1317.png)

基础能力雷达对照 Qwen3.5-Omni-Flash 与 Gemini 3.5 Flash-Lite，维度共十个：GPQA Diamond、AIME26 (8 avg@16)、Daily-Omni、Video-MME-v2、VoiceBench、MMAU、Seed-TTS-Eval EN WER↓、VStyle EN、MMMU-Pro、MATH-Vision。完整榜单随开源一起放出 [22:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1330)。

## 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus

全双工解决「边说边听」，不解决「边说边办」：用户前一秒让查天气，后一秒让查机票，中间还要模型陪着说话，前台不能因为等工具结果就沉默。B10 到 B11 补的是这一层。

### DuFlex：配置感知、交互规则与工具范围

DuFlex 复用同一个模型，三栏各对应一个可配置面 [45:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2758)：

- **按需感知世界**：音视频不必同时接入；只给视频就做视频理解，只给音频就退化成语音问答，要哪些模态由场景决定 [46:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2795)。
- **提示词引导交互**：交互逻辑由提示词控制，改提示词就能把模型放进游戏互动、工作流程等场景 [46:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2776)。
- **复用现有工具**：沿用现有 API 的调用方式，别家模型 API 与自己部署的模型都能接，不要求另立一套异构接口 [46:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2808)。

### CPM-o Desktop：前台持续对话，后台并行执行

B11 把系统画成前台、总线、后台三段 [48:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2922)：

- **前台 MiniCPM-o 5.5**：接收音频 / 视频 / 文本，用 Listen ⇄ Speak 做感知、响应与决策，输出音频和文本；需要工具时经 Call/Result 与 AgentBus 交换；身上还带一组轻量、低延迟的前台工具。
- **AgentBus 消息总线**：连接前台与后台，负责消息队列与任务状态。
- **后台智能体**：按 Plan·Reason·Act 跑长任务与并行任务，下挂 Tools & agents（Search、Shell、MCP、Coding agents）。
- **Shared context & memory**：横跨前后台，放对话、记忆、状态与上下文。

![B11 CPM-o Desktop 架构：前台 MiniCPM-o 5.5 与后台智能体经 AgentBus 消息总线通信，底部是共享的 Shared context & memory。](images/frame-2833.png)

Listen / Speak 判定继承 4.5：每一秒（一个 trunk）做一次决策，决定此刻开口输出还是继续听 [49:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2941)。5.5 在前台多了一步工具发起：发现需要调工具才能回答，就把工具包发出去。

<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 860 400" width="100%" role="img" aria-label="AgentBus 前后台协作时序示意图">
<defs><marker id="ab-arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="currentColor"/></marker></defs>
<g stroke="currentColor" stroke-width="1.6" fill="none" font-family="inherit">
<rect x="30" y="8" width="140" height="34" rx="6"/><text x="100" y="30" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">用户</text>
<rect x="230" y="8" width="240" height="34" rx="6"/><text x="350" y="30" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">前台 MiniCPM-o 5.5</text>
<rect x="640" y="8" width="190" height="34" rx="6"/><text x="735" y="30" text-anchor="middle" font-size="14" fill="currentColor" stroke="none">后台智能体</text>
<text x="590" y="58" text-anchor="middle" font-size="12" fill="currentColor" stroke="none">（经 AgentBus 消息总线，前台不阻塞）</text>
<line x1="100" y1="78" x2="350" y2="78" marker-end="url(#ab-arrow)"/>
<text x="225" y="70" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">音频 / 视频 / 文本（每秒 1 个 trunk）</text>
<line x1="350" y1="106" x2="100" y2="106" marker-end="url(#ab-arrow)"/>
<text x="225" y="98" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">语音回应（Listen ⇄ Speak）</text>
<line x1="350" y1="144" x2="735" y2="144" marker-end="url(#ab-arrow)"/>
<text x="542" y="136" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">Call 委派：工具调用 / 子任务（入队等待执行）</text>
<line x1="735" y1="174" x2="350" y2="174" marker-end="url(#ab-arrow)"/>
<text x="542" y="166" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">进度 / 问题（异步上报，前台随时取用）</text>
<line x1="100" y1="212" x2="350" y2="212" marker-end="url(#ab-arrow)"/>
<text x="225" y="204" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">用户中途改口</text>
<line x1="350" y1="244" x2="735" y2="244" marker-end="url(#ab-arrow)"/>
<text x="542" y="236" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">跟进 / 取消（补充要求或终止后台任务）</text>
<line x1="735" y1="276" x2="350" y2="276" marker-end="url(#ab-arrow)"/>
<text x="542" y="268" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">结果 Result（任意时刻回收）</text>
<line x1="350" y1="304" x2="100" y2="304" marker-end="url(#ab-arrow)"/>
<text x="225" y="296" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">前台继续对话并汇报结果</text>
<rect x="30" y="326" width="800" height="30" rx="6"/>
<text x="430" y="346" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">AgentBus 消息总线：委派 / 跟进 / 取消 / 结果 / 问题 / 进度（记录派出的任务、状态与结果）</text>
<rect x="30" y="362" width="800" height="30" rx="6"/>
<text x="430" y="382" text-anchor="middle" font-size="13" fill="currentColor" stroke="none">Shared context &amp; memory：对话 / 记忆 / 状态 / 上下文（前后台共享，也可配置为不共享）</text>
</g>
</svg>

加一层 AgentBus 是为了接住不串行的节奏：请求会积累，前一秒查天气，后一秒查机票，请求多到需要排队 [49:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2982)。消息队列记录什么时刻派了什么任务、当前状态、结果如何、是否完成，同时承接取消、关闭、结束等控制消息——用户说「不查了」，前台经 AgentBus 补充要求或取消后台任务。

后台任务分长短两类。查天气这类短任务很快出结果；「玩一个工具」「切水果」这类长任务没有直路，后台智能体要自己迭代判断任务是否完成，并在任意阶段结果回来时与消息总线交互 [50:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3046)。闷头跑不管用户是不合格的实现：

> 你接收到一个任务，做了半个小时，也没有跟用户来讲，那这个是很差的一个实现。

后台用什么模型是自由的：可以是智能体本体，也可以接 API；官方会开源一个示例智能体供修改 [51:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3097)。整个过程相当于前后台互相 share KV，后台调用能与前台有较好交互，也支持配置成不共享 KV。

### 前后台与端侧的关键配置

- **前台能答的不调后台**：按难度和是否需要外部能力分流；长程、复杂或必须联网查工具的问题才交后台 [1:12:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4328)。后台也可以用 5.5 自己调自己 [1:13:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4399)。
- **前后台可以拆开选模型**：本质上拆得开，5.5 当前台，后台用什么模型或 API 自己选 [35:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2124)、[35:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2135)。sub-agent 拿到的可以理解为「当前 KV + 一个请求」 [31:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1903)。
- **思考预算可控**：每个 trunk 里可以设 budget，超时就把思考量设少一点；也可用 3 秒的 trunk 拼成一个长思考完成一次调用 [32:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1944)、[32:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1961)、[32:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1971)。
- **工具延迟取决于工具**：模型本身不是工具执行者，好的工具几毫秒到 100 ms 以内都能做到 [33:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2018)、[34:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2051)。
- **训练必须端到端**：模块可以按需拿掉（不放音频可做纯视频描述，拿掉 TTS 就是响应更快的 agent 模型），但各模块不能各自单训再拼，必须端到端训练才能把视觉、音频、语言、语音特征结合好 [1:07:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4057)。
- **KV 与记忆**：原生 KV 是长窗口，够几十分钟实时聊天；长期记忆交给 agent 或后台用 RAG 一类方法记 [1:15:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4520)、[37:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2222)。记忆可在每个 trunk 结束、知道还剩多少时间片时加载 [55:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3328)。
- **投机解码可做**：每个 trunk 内都能投机，包括思考部分；代价是整体更复杂 [1:11:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4283)。
- **端侧引擎**：iPad 上跑的是自研的 llama.cpp-omni [31:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1862)，端侧没有并发、单 session 就够 [1:33:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5606)。

### 三个功耗量级

B12 摆出三个功率参照：DGX H100 服务器最大功率 **10,200 W**，人脑代谢约 **20 W**，终端设备做视频通话的示例是 **< 200 W**；结论是只靠终端算力，5.5 也能时刻陪在身边 [52:59](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3179)。端侧模型能完成同样的智能化就很节能，既省资源也省钱，所以团队持续做端侧 [53:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3183)。

![B12「以低功耗独立运行」：10,200 W 的 DGX H100 服务器、约 20 W 的人脑、<200 W 的终端视频通话三个功率量级对比。](images/frame-3175.png)

### 社区实测：一句话操作浏览器并整理备忘录

云端 API 的一次实测：一句语音指令「打开谷歌浏览器，Aqara 智能家居官网，看一下产品中心里都有哪些产品，然后全部整理到我的备忘录里」[1:45:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6307)。

模型自己拉起 Chrome、输入网址、处理证书拦截弹窗、进入产品中心逐类翻看、打开备忘录新建笔记，中间没有人接手 [1:46:29](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6389)。结果按「安防监控 / 智能门锁 / 智能开关与生活电器 / 全屋环境与照明 / Aqara 优选与生态合作」五类分好，列出各个型号。

![社区实测：一句话让 AI 逛 Aqara 官网，把官网产品按类别整理进备忘录；顶部显示「正在聆听 MiniCPM-o 5.5 · 实时听看中」。](images/frame-6372.png)

整条链路由 5.5 做所有调用，开头只有一句问题，后面的逻辑全部由它自己解决，令讲者觉得「超出想象」[1:46:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6397)。

## 端侧内存墙与 LES 1.0 前瞻专家调度

LES 1.0 要解决的是内存受限条件下的 MoE 端侧推理：MoE 在服务器上为了省算力，到端侧先要回答「装不装得下」，再回答「读不读得过来」[1:21:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4865)。

### 三年三代与 12 GB 的内存账

C2 把端侧模型排成三年三代 [1:20:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4803)：2024 年 MiniCPM-Llama3-V 2.5，8B dense，在 iPad 上首次真机演示；2025 年 MiniCPM-V 4.0，4B，落到 iPhone；2026 年 MiniCPM-V 4.7，35B-A3B MoE，在手机上跑起来，支撑它的是 LES 1.0。

![C2「三年三代」：2024 年 MiniCPM-Llama3-V 2.5（8B，iPad）→ 2025 年 MiniCPM-V 4.0（4B，iPhone）→ 2026 年 MiniCPM-V 4.7（35B-A3B MoE，手机）](images/frame-4780.png)

参数总量从 8B 到 4B 再回到 35B-A3B：总量回升，但每个 token 只激活一小撮专家，靠 MoE 把智能密度抬上去；代价是内存账更难算，因为 5.5 在 35B-A3B 主干之外还带着 ViT、APM、TTS、Token2Wav 等模块 [1:20:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4824)。

D2 把一台 12 GB 设备的内存拆成固定预算 [1:22:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4923)：

| 12 GB 设备的内存账 | 占用 |
|---|---|
| 系统与常驻服务 | 约 5 GB |
| KV cache | 约 2 GB |
| 可放权重 | 约 5 GB |
| 单个 App 内存上限 | 约 7 GB（超出即被系统终止） |
| dense 模型所需合计 | 约 20 GB |

dense 方式需要约 20 GB，远远越过这条线。这条线由模型结构决定，调度绕不开——想留在设备上，只能换模型结构或换权重的存放方式。

### MoE 省的是内存，代价转到读取

把 MoE 模型放进小内存，大头的专家放到 SSD [1:22:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4930)，权重账目如下 [1:22:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4940)：

| D3 的权重账目 | 数字 |
|---|---|
| 常驻内存权重（注意力、词表、Router） | 2.2 B |
| SSD 上的专家权重 | 32.2 B |
| 专家总数 | 10,240 个 = 40 层 × 每层 256 个 |
| 专家占全部参数 | 93.6% |
| 每 token 实际用到 | 320 个（8 个 × 40 层），占 3.1% |
| 内存占用 | 降到原来的 1/15 |

内存问题解决了，代价整体转移到读取。直接按需从 SSD 读专家只有 2–3 tok/s，目标是 15 tok/s 的可用级别 [1:22:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4960)。内存峰值已压到 3 GB（此前方案需要 21.7 GB），但 iPhone 实测解码只有 2–3 tok/s：一句一百个 token 的回复要等半分钟，瓶颈从内存转到 I/O。

![D 页「内存装得下，吞吐不足以支撑交互」：内存峰值 3 GB，iPhone 实测解码只有 2–3 tok/s，瓶颈从内存转到 I/O](images/frame-4950.png)

### 耗时落在两次同步之间

单 token 耗时 300 ms，其中计算只占 50 ms，其余 250 ms 都在等 [1:22:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4971)：

$$300\ \text{ms} = 50\ \text{ms（计算）} + 250\ \text{ms（等待）}$$

一层里 GPU 与 CPU 交替五步：GPU 选出该层要用的 8 个专家；CPU 回读专家 id、确定槽位；SSD 把该专家的三段权重一次读入；CPU 写回 slot_ids；GPU 按槽位号取权重相乘。每一步都要等上一步的产物，单个 token 走 40 层、每层两次同步，就是 80 次同步。

### 复用下一层 Router，提前预读候选专家

既然算力只占 50 ms，就把读取塞进计算里：算第 $L$ 层的同时，把第 $L+1$ 层要用的专家权重提前搬进来，预读与当前层计算重叠，总读取字节数不变、只是不再站在关键路径上 [1:23:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4984)。

窗口很窄：一层计算窗口 25 ms，只够从 SSD 读进 8 个专家，而读完一层全部 256 个专家要几十毫秒 [1:23:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5000)。更麻烦的是时间上的互斥：第 $l+1$ 层的输入要等第 $l$ 层算完才产生，下一层选哪些专家又要等输入送进 Router 才定下来，名单产生的时刻正是读取必须结束的时刻 [1:23:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5017)、[1:23:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5026)。

LES 的解法是绕开互斥：拿第 $l$ 层的输入提前问一次第 $l+1$ 层的 Router，得到候选专家集合，按这个集合异步预读权重 [1:24:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5041)。之所以比较准，靠的是残差连接让相邻层隐状态足够接近 [1:24:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5052)。Router 成本也小：单层 Router 只有 0.52 M 参数，被选中的专家约 25.2 M，Router 约为专家计算的 2% [1:24:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5060)。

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

预测只用于数据搬运：第 $l+1$ 层仍由真实 Router 决议，命中即用，未命中按需补读 [1:24:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5080)。提前问 Router 需要下一层输入的近似，拿不到就用第 $l$ 层隐状态加残差增量代替：

$$h_{l+1} \approx h_l + \Delta$$

近似只决定「什么时候搬数据」，真正用哪些专家仍由真实 Router 决定，选错了就按真实路由重算，输出不变 [1:24:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5083)。整块是 training-free 的：不改权重，也不重训 [1:25:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5134)。

### 命中率与消融实验

候选专家取多少，是命中率与读取量的权衡：top-8 命中约 80%，扩到 top-16 命中约 96% 但读取量翻倍。默认取 top-8，读取量只有一半，miss 的专家走按需读取，只是不再享受「提前到达」[1:25:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5100)。

![命中分析：预读候选 top-8 命中约 80%，扩到 top-16 命中约 96%，代价是读取量翻倍](images/frame-5090.png)

逐项叠加的 decode 吞吐（tok/s）[1:25:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5100)：

| 配置（逐项叠加） | iPhone 18 Pro Max | iPad Pro M4 | 相对基准 |
|---|---|---|---|
| 基准 · 按需读取 | 3.38 | 2.97 | 1.00× |
| + 前瞻调度 | 6.57 | 6.22 | 1.94× / 2.09× |
| + 调度与加载优化 | 11.34 | 9.81 | 3.36× / 3.30× |
| + 分层量化 | 17.16 | 14.92 | 5.08× / 5.02× |
| + 投机解码 | 20.51 | 17.39 | 6.07× / 5.86× |

单是前瞻调度就把 3.38 / 2.97 抬到 6.57 / 6.22，接近 2 倍；叠到投机解码 20.51 / 17.39，两端都越过可用线。

![消融实验：按需读取 3.38/2.97 tok/s，逐项叠加到投机解码 20.51/17.39 tok/s（6.07× / 5.86×），iPhone 与 iPad 两端均越过可用线](images/frame-5100.png)

> [!NOTE]
> 表里的 iPad Pro M4 指苹果平板 M4 芯片；后文 MiniMax 的 M4 是另一个模型，同名不同物。

1.0 在 10 月初做出、11 月开源，速度从两三个 token 每秒做到 15+ tok/s，配套手段还包括专家重排与分级量化 [1:25:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5105)。讲者认为这项技术比较普世，之后 MiniMax 等团队把前瞻调度用到了 KV 上 [1:25:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5145)。

## LES 2.0：全链路推理优化与三端部署

LES 1.0 只覆盖 decode 阶段；到 5.5，模型要同时跑在移动端、PC 端和边缘端，LM 之外又多了 ViT、APM、TTS、Token2Wav，可用内存更紧；每一秒还要依次完成编码、prefill、decode 和语音生成，加速对象从 decode 扩展到整条序列 [1:26:29](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5189)。

### 三端场景与双重约束

C3 按内存与用途分三档 [1:26:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5200)：

| 场景 | 设备与内存档位 | 目标 |
|---|---|---|
| 移动端 | 手机 12 GB · 平板 16 GB | 端侧全双工全模态实时交互 |
| PC 端 | 16 GB 及以上 | 完整优化与长期驻留体验 |
| 边缘端（具身） | 边缘盒子 · 机器人 | 面向具身智能与边缘部署 |

![C3 三端场景：基于 LES 2.0 同时覆盖移动端（手机 12 GB / 平板 16 GB）、PC 端（16 GB 及以上）与边缘端（具身）](images/frame-6087.png)

端侧全模态实时交互受两条硬线约束 [1:26:47](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5207)：内存上 35B-A3B MoE 的权重有 20+ GB，设备可用内存只有 12–16 GB，专家权重必须放在固态存储上按需读取，且读取不能阻塞关键路径；时延上每 1 秒一帧，帧内跑完编码 → 预填充 → 解码 → 语音，输入流与输出流同时活跃、互不阻塞，单帧必须在 1 秒内完成 [1:27:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5233)。

### 四层流水线：多生产者—多消费者队列

C5 把引擎画成四个阶段 [1:27:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5261)：

1. **采集与编码**：相机画面、麦克风音频与控制事件进入编码队列，视觉与音频两路编码并行。
2. **全双工推理**：预填充队列喂给 LLM 做预填充、解码与听说判定，文本响应和 Agent 调用都在这一步产生 [1:28:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5295)。
3. **语音合成**：Talker 从 LLM 输出队列取走语音单元，生成声学词元。
4. **波形与播放**：Token2Wav Encoder → DiT → Vocoder 生成音频块，播放器以 24 kHz PCM 回调消费 [1:28:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5314)。

![C5 引擎总览：采集与编码 → 全双工推理 → Talker 语音合成 → Token2Wav 与播放四层流水线，层间以有界队列衔接](images/frame-5248.png)

队列是有界 FIFO，队列满时生产者等待，形成背压；同一推理线程串行访问模型上下文，多个消费者按各自节奏取用 [1:27:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5273)。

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

### 调度：预填充阶段也预读

1.0 只对 decode 做前瞻，2.0 把预读调度扩展到预填充（Prefill）阶段 [1:29:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5350)。原方案按需读取时读写串行，读取时间直接计入帧耗时；2.0 预测下一层候选专家，异步读取与当前层计算重叠，同时限制预读并发，避免与按需读取争抢存储带宽。预测只决定何时搬数据，计算由真实 Router 决定，输出不变：

> 真路径决定输出，假路径只决定什么时候搬数据。[1:29:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5362)

![C6 P/D 两阶段预读：预填充阶段也提前预测下一层候选专家，异步读取与当前层计算重叠；预测仅用于搬运数据，输出不变](images/frame-5338.png)

**预读容错**：按层类型决定是否采用预测路由 [1:29:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5390)。精度不敏感层直接用预测的专家集合完成本层计算，专家与路由权重出自同一组概率，结果自洽；敏感层与整层常驻层保留本层真实 Router 的输出以保护精度。哪层敏感针对特定模型、特定层确定，不能直接套用到同尺寸的其他模型 [1:30:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5405)。这种有损改造给逐模型适配，是 1.0 与 2.0 的一处本质差异 [1:39:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5970)。

### 多级缓存与权重布局

相邻帧同一层选中的专家大量重合，2.0 把内存拆成一套公用的多级池 [1:30:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5419)：

| 级别 | 作用 |
| --- | --- |
| L1 解码窗口常驻 | 已驻留的专家直接参与计算 |
| L2 预读暂存 | 预读结果暂存，不淘汰缓存区 |
| L3 预填充写回 | 高频专家写回该层窗口 |
| L4 SSD 按需读取 | 未命中时按文件偏移读取 |

常规权重布局按张量族分开存放：全部 gate、全部 up、全部 down 各在一处，读一个专家要三次分散读取。2.0 改为专家连续布局：权重放进单个 GGUF 文件，每个 expert 的 gate/up/down 相邻，一次连续读取直接写入设备可见内存 [1:30:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5443)。

### 层间并行：相邻两层同时计算

C10 把同一组 base 输入同时送进相邻两层计算，再按 Δ-merge 得到下一组 [1:31:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5476)：

$$
h_{\text{next}} = \text{base} + \sum_{i \in \{A, B\}} \bigl(\text{out}_i - \text{base}\bigr)
$$

两项输出都相对同一个 base 做增量，再叠回 base。剪枝之后一层只需要 2–3 个专家，原来够读 8 个专家的时间可以同时读两层、算两层 [1:32:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5542)。这是可选开关，属于有损手段 [1:31:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5486)。

### 剪枝、推理栈重构与多核心协同

- **专家池剪枝**：每 8 个专家保留 6 个，合计 256 → 192，按逐层专家敏感度决定裁掉谁；保留专家的量化数据逐字节不变，不重新量化 [1:31:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5494)。
- **逐层 Top-K 剪枝**：预填充与解码阶段的专家使用分布不同，分别建模每层保留几个专家；每层 top-k 也一并剪枝，不必严格维持「每个 token 都走 8 个专家」[1:31:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5502)。
- **推理栈与算子重构**：以 C++ 重写 Token2Wav 全流程（Talker 的 audio tokens → encoder conformer → 5 步流匹配的 Token2Mel → 因果声码器生成 24 kHz PCM）；Metal 算子做等价重构，覆盖卷积展开、权重预排、归约与投影，数学语义不变，减少中间张量读写 [1:32:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5557)。
- **多核心协同**：ViT 与声学扩散模型 DiT 整体导出为 CoreML，在 NPU 上执行；LLM、Talker、Token2Wav 留在 GPU（Metal）。NPU 计算功耗更轻，持续在线的模型每秒都要跑，能放轻的模块就放到轻的核上 [1:32:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5574)、[1:33:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5585)。

> [!NOTE]
> 层间并行、专家池剪枝、逐层 Top-K 剪枝、混合量化都属于有损手段，要逐项做验证：机评包含公开 benchmark 与内部自定义数据集，人评在部署上线后打分 [1:34:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5686)。

### 一套引擎与端侧原型

C15 列出的部署形态覆盖移动端（手机·平板）、边缘端（具身）（边缘盒子·机器人）、PC 端（桌面·长期驻留）与 Web 与云端（浏览器·服务端 API），核心是一套 **llama.cpp-omni** 统一推理引擎，同一套模型产物按设备内存与算力分档配置参数 [1:33:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5606)。

C16 的 iPad 原型链路是相机画面加麦克风 → 本地推理（全双工·全模态）→ 语音播报，边看、边听、边说，全程无需联网 [1:33:40](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5620)。

![C16「iPad：首个端侧全双工全模态实时交互原型」：相机画面 + 麦克风 → 本地全双工全模态推理 → 语音播报，边看、边听、边说且全程无需联网](images/frame-5623.png)

落地边界：打断延迟仍按每秒一个 trunk 结算，落在 trunk 尾部可在一秒内响应，落在后半段则一秒多 [1:35:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=5748)；最低配置是较新的 iPad 和 iPhone，部分安卓旗舰也可以，千元机目前跑不动 [1:40:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6000)；2.0 仍是 training-free [1:40:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6025)。把模型放在本地也用隐私回答了端侧形态的顾虑：陪伴式设备本地放一个小盒子加一块屏幕就能跑，数据完全属于自己 [1:41:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6084)。
