---
title: 第 5 章 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: DuFlex、CPM-o Desktop、AgentBus 消息总线与共享 KV，外加 10,200W / 20W / <200W 三档功耗和全双工答疑。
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

## 第 5 章 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus

全双工解决「边说边听」，不解决「边说边办」。用户前一秒让查天气，后一秒让查机票，中间还要求模型一直陪着说话；前台不能因为等一个工具结果就沉默。B10 到 B11 补的是这一层：DuFlex 把感知、交互规则和工具范围做成可配置，CPM-o Desktop 用 AgentBus 把「陪聊」和「干活」拆到前后台两个执行位置 [45:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2746)。

### DuFlex：按需调整感知、交互规则与工具范围 (B10)

DuFlex 的副标题是「复用同一个模型，按需调整感知方式、交互规则、工具范围」，页面三栏各对应一个配置面 [45:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2758)。

- **按需感知世界**：音视频不必同时接入。只给视频就做视频理解，只给纯音频就退化成语音问答模型；要哪些模态由场景决定 [46:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2795)。
- **提示词引导交互**：交互逻辑由提示词控制，改提示词就能把同一个模型放进游戏互动、工作流程等任意场景 [46:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2776)。
- **复用现有工具**：工具调用沿用现有 API 的调用方式，别的模型 API 和自己部署的模型都能接；没有另立一套完全异构的接口要求重新适配 [46:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2808)。

三栏合起来，DuFlex 的定制单位是配置，无需重新训练模型。它也是后面前后台协作能按场景换交互规则的前提。

### CPM-o Desktop：前台持续对话，后台并行执行任务 (B11)

B11 的图把系统画成前台、总线、后台三段。用户输入（音频 / 视频 / 文本）进 **前台 MiniCPM-o 5.5**，前台用 Listen ⇄ Speak 做感知、响应与决策，向用户输出音频和文本；需要工具时经 Call/Result 与 **AgentBus 消息总线**交换；AgentBus 连到 **后台智能体**，后台按 Plan·Reason·Act 跑长任务与并行任务，下面挂 Tools & agents（Search、Shell、MCP、Coding agents）。前台身上还带一组轻量、低延迟、可直接调用的前台工具；底部 **Shared context & memory** 横跨前后台，放对话、记忆、状态与上下文 [48:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2922)。

![B11 CPM-o Desktop 架构：前台 MiniCPM-o 5.5 与后台智能体经 AgentBus 消息总线通信，底部是共享的 Shared context & memory。](images/frame-2833.png)

Listen / Speak 判定继承 4.5：每一秒（一个 trunk）做一次决策，决定此刻开口输出，还是继续听 [49:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2941)。5.5 在前台多了一步工具发起——发现需要调工具才能回答，就把工具包发出去。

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

中间加一层 AgentBus，是为了接住不串行的节奏。用户不会等一个任务结束才问下一个，任务也不一定一条线走：前一秒查天气，后一秒查机票，请求多到会积累 [49:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2982)。消息队列负责记录：什么时刻派了什么任务、当前状态、结果如何、有没有完成。队列同时承接取消、关闭、结束等控制消息——用户中途改口说「不查了」，前台就经 AgentBus 补充要求或取消后台任务。

后台任务分长短两类。查天气这类短任务很快出结果；「玩一个工具」「切水果」这类长任务没有直路，后台智能体要自己迭代任务是否完成，并在任意阶段结果回来时与消息总线交互 [50:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3046)。讲者直接批评那种闷头跑的实现：

> 你接收到一个任务，做了半个小时，也没有跟用户来讲，那这个是很差的一个实现。

后台用什么模型是自由的：可以是一个智能体本体，也可以接一些 API；官方会提供并开源一个示例，用户可自行修改 [51:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3097)。整个过程相当于前后台互相 share KV，后台调用能和前台有较好交互，不必让两边完全互不了解；也支持配置成不共享 KV。

### 以低功耗独立运行 (B12)

B12 摆出三个功率量级做参照：一台 DGX H100 服务器最大功率 **10,200 W**，人脑代谢功率约 **20 W**，终端设备做视频通话的示例是 **< 200 W**。结论是只靠终端算力，MiniCPM-o 5.5 也能时刻陪在身边 [52:59](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3179)。

![B12「以低功耗独立运行」：10,200 W 的 DGX H100 服务器、约 20 W 的人脑、<200 W 的终端视频通话三个功率量级对比。](images/frame-3175.png)

讲者把理由说得很直接：大模型跑一次功率很大，端侧模型能完成智能化就很节能，既省资源也省钱，所以团队持续做端侧 [53:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3183)。

### LES 2.0 高效推理部署：预告页 (B13)

B13 是给第 7 章埋的预告。页首的背景是终端设备内存有限，需要从闪存按需读取专家权重；生成语音和处理新输入时，模型都可能停下来等数据。左侧仍放 1.0 的前瞻专家调度示意：40 层、每层 256 个专家，每个 token 只用其中 8 个；SSD 上放 32.2 B 专家权重，Router 0.52 M 选中专家 25.2 M；做法是预测专家——拿本层输入先看下一层 Router，把下一层的权重提前读进来 [53:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3210)。

右侧把 2.0 的方向压成四条 [53:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3216)：

- 处理新输入时也能预读（Prefill）；
- 让读取和计算同时进行；
- 减少读取量：分层剪枝与混合量化；
- 分配计算任务：NPU 与 GPU 协同。

讲者说左侧图还是 1.0 的方案，团队在这个部分也做了工作，让它能跑在 iPad 上；完整内容由第 7 章另一份 PPT 展开 [53:44](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3224)。

![B13「LES 2.0 高效推理部署」剧透页：左侧前瞻专家调度示意（256 个专家每 token 只用 8 个），右侧把预读扩展到 Prefill、读取与计算并行、减少读取量与分配计算任务等方向。](images/frame-3210.png)

### 未来展望 (B14)

B14「未来展望」列四个方向：更高频的交互、更深入的思考、直接改造物理世界、长期记忆 [53:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3228)。页面只投了这四行，讲者没有逐条展开，随即转回答疑。

### 适应不同场景的交互需求 (B15)

B15 把 A9 的三场景页再放一次，对照关系是：**游戏搭子**（动态视觉 + 快速工具调用）、**睡前管家**（物体定位 + 动态 UI 交互）、**点菜帮手**（原生记忆 + 智能 UI 交互）[58:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3481)。同一套模型覆盖三种能力组合，差别在工具与记忆怎么配。

角色扮演的问题在这里一并作答：训练时没有专门为角色扮演做一轮，但数据集里本来就有大量「你是一个什么工具 / 任务 / agent、现在要配合用户做什么」的样本 [57:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3452)。官方会提供游戏助手、点菜助手、提醒这类角色，自定义角色由用户自己定义。

### 能力演进再放：下一步是什么 (B2)

B2「多模态能力演进」在 58:49 再放，演进线到 2026.02 的 MiniCPM-o 4.5（视听全双工）为止；页末多了一句「今天 下一步是什么？」。讲者借这张图说明能力是分阶段长出来的：全双工一定在训练后期引入，不可能在图片对齐还没做完时就开始训全双工 [59:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3545)。5.5 的回答是在同一个模型里加入「边思考边行动」。

### 现场答疑：半双工靠 VAD，全双工听所有声音

有人问全双工模型的音乐理解，具体到识别和弦与固定音高。讲者先讲半双工的边界：半双工通常依赖 VAD（语音活动检测）识别人声，判断人有没有说完，说完再交给模型回应 [1:02:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3770)。倒水、敲门、敲桌子、拉小提琴还是拉大提琴，以及音乐，这些声音没有人声、也没有「说完」的边界，半双工很难完整理解。

> 你不可能针对任何一个音乐、做无限的这个 VAD……所以这一定是全双工的模型，能够支持去听所有的声音。

这就是讲者说「只有全双工模型才能支持去听所有声音」的理由 [1:03:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3793)。至于和弦与固定音高，团队没有专门测过，讲者自己也对音乐了解有限，建议直接拿 5.5 的 API 试。

伸懒腰是讲者反复拿来演示全双工必要性的例子。学生想不起最后一个单词，没说话，只是伸懒腰；模型看见动作，主动说出「这个单词是 stretch，就是伸懒腰的意思」[1:05:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3900)。讲者的对照是：半双工要等用户开口说「我伸个懒腰，你猜这是什么词」才会反应；全双工是看着动作不对，就在用户没开口时主动提示。同一类能力还有主动提醒——做菜时提醒放盐、看家时提醒异常，都靠模型一直听、一直看，不等提问。

打断延迟的提问紧接着来。讲者承认 4.5 的用户语音打断延迟在 2–3 秒量级，当时觉得还行，但团队一直认为响应越快越好，后面会持续优化 [1:07:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4028)。5.5 仍按每秒一个 trunk 处理输入，打断落在 trunk 尾部可以在一秒内响应，落在别处则是一秒多。

### 现场答疑：模块可拆，训练必须端到端

「一个模型还是多个模块」的答案是：模块解耦，训练端到端 [1:07:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4057)。解耦体现在可以按需拿掉输入输出——不放视频就不走视觉特征提取；不放音频可以做纯视频描述；把 TTS 拿掉，就是一个响应很快、类似 Skydive 的 agent 模型。但各模块不能各自单训再拼起来，必须端到端训练，视觉、音频、语言、语音的特征才能在模型里结合好。

### 现场答疑：跨时间片思考、微调与投机解码 (B9 回翻)

思考如果超过一个时间片，会不会被截断、质量变差？讲者说不会截断：每一秒在保证语音生成的同时，会留出额外空间生成思考与 agent 调用；第一秒没想完，第二个 trunk 就接着上一段思考继续想，直到 agent 调用完成 [1:09:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4159)。讲者承认对质量可能有一点影响，需要定量测试，但团队认为质量还好。

微调方面，5.5 会尽量支持 LoRA 一类微调；全双工模型确实不好微调，各种框架适配起来也困难 [1:10:21](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4221)。2 月做 4.5 时只有自家的 llama.cpp-omni 能跑，vLLM-Omni 社区一起做了适配；讲者相信推理、训练、微调的生态会随开源继续跟上。

投机解码也可以做：每个 trunk 内都能投机，包括思考部分；单独对某一部分投机也可以；代价是整体比普通模型复杂，要靠社区一起推进 [1:11:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4283)。

### 现场答疑：前后台分工、工具边界、开源与 KV 记忆 (B9 回翻)

任务到了谁那里，按难度和是否需要外部能力分：前台能直接回答的就不调后台，由前台模型自己思考；长程问题、复杂问题，或必须联网查工具的问题才交给后台 [1:12:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4328)。进后台的问题不一定都超级复杂，查天气这类也会很快出结果。

后台服务方自由选择：别的模型、云端 API 都行；也可以拿 MiniCPM-o 5.5 自己调自己——如果 35B-A3B 这个体量能完成该任务，自调没问题 [1:13:19](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4399)。TTS 在概念上像连在模型上的模块，模型输出一部分给语音模块、一部分给 agent 模块，逻辑上平级。即使是端侧小模型，也没有小到不值得加速的程度，能加速就继续加速。

工具范围没有固定清单，更多是一套格式逻辑：各家模型 API、服务 API，以及像演示里扫地机器人这样的设备调用，都可以接在前面，模型自己会调用 [1:14:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4466)。

开源节奏上，现在已能通过 API 使用；权重会在近期开源，讲者连说「很快」[1:11:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4316)。这套 AgentBus 与示例智能体也会开源，允许按自己的需求修改。

长期对话是否会压缩 KV：讲者说原生 KV 是长窗口，够几十分钟聊天，目标是做到真正 7×24 小时的服务 [1:15:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4520)。长期记忆交给 agent 或后台去记录，不靠无限压缩 KV——压缩终究有上限，压的过程中还要处理怎么压、压哪些。4.5 上「压缩 KV 保留文本」的机制仍然保留。

记忆的抽取与加载：前后台基于同一份 KV，每个 trunk 的开始或结束都可以把记忆加进来，讲者通常推荐在 trunk 结束时做，因为那时才知道还剩多少时间片可用 [55:18](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=3318)。至于「加载哪块记忆」不好用鲁棒规则判断，团队更倾向让模型感知 KV 里的全部内容，相信训练得足够好的模型能处理。音视频传输上，音频每秒连续输入，视频目前按每秒一张切帧，视频也可以不给。

缺失模态推理也沿 trunk 规则：4.5 与 5.5 都把每一秒里现有的东西（有没有声音都算）组成一个 trunk，没有 request-response 的等待 [1:17:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=4658)。
