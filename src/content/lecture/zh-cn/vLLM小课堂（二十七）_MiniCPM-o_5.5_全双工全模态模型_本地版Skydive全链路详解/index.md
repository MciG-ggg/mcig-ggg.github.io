---
title: vLLM小课堂（二十七）：MiniCPM-o 5.5, 震惊到眩晕瘫坐，史上最强全双工全模态模型，本地版skydive全链路详解
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 面壁智能蔡天驰拆解 MiniCPM-o 5.5：原生全双工全模态的 Omni-Flow 到 OmniAgent-Flow 前后台协作与 AgentBus，以及让 35B-A3B MoE 在 iPad/iPhone 上实时跑起来的 LES 2.0 端侧推理优化。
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

MiniCPM-o 5.5 要解决的问题是：模型能不能像人一样，边听边看边说，同时在后台思考和调用工具，并且把这一切塞进手机和平板。这篇讲义按直播的三套分享顺序走：先用「智能溢出」和现场演示说明为什么要做全双工全模态；再从 Omni-Flow 讲到 OmniAgent-Flow，讲清前台模型、AgentBus 和后台智能体怎样分工；最后拆 LES 1.0 的前瞻专家调度和 LES 2.0 的全链路推理优化，看 35B-A3B MoE 怎样在 iPad 上的全双工实时交互里跑起来。

- 开场与演示：从「智能溢出」到全双工全模态 — LLM 的能力已经溢出，为什么大多数人还没感受到；MiniCPM-o 5.5 的定位与书店、英语陪练、番茄钟三段现场演示
- 发布答疑、能力评测与三大核心技术 — 开源节奏、前后台工具调用、35B-A3B 结构、A7 评测分数，以及 OmniAgent-Flow / DuFlex / LES 2.0 三根支柱
- 三场景演示与「合二为一」 — 游戏搭子、睡前管家、点菜帮手，语音控制切水果，Skydive + GPT-Live-1.2 以后怎样合到端侧设备
- 从前沿看差异：多模态演进与 OmniAgent-Flow — 从图文对齐到视听全双工的五阶段、Omni-Flow 的同一条时间轴，以及从 Omni-Flow 到 OmniAgent-Flow 多了哪一步
- 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus — 前台模型持续对话、后台智能体并行执行；AgentBus 的消息类型、KV 共享、长任务，以及 10,200W / 20W / <200W 三档功耗
- 端侧内存墙与 LES 前瞻专家调度（LES 1.0） — 12 GB 设备内存里的 MoE 账本、耗时落在两次同步之间，以及复用下一层 Router 做预读的命中率与消融实验
- LES 2.0：全链路推理优化与三端部署 — 四层流水线，P/D 两阶段预读、预读容错、多级缓存、层间并行、剪枝、算子重构、NPU/GPU 异构与 iPad 原型
- 社区实测与收尾答疑 — 一句话让 AI 逛 Aqara 官网并整理进备忘录的社区实测，以及 Skydive 对比、API 计费和端侧部署的收尾答疑

## 开场与演示：从「智能溢出」到全双工全模态

12 月 23 日 TECHDAY 2026 现场的三场分享被搬到 vLLM 小课堂的直播间重讲，主讲是面壁智能的蔡天驰。第一套产品分享的 Keynote 由姚远准备，第二套《全双工全模态模型前沿技术》署名余天予，第三套《Omni 高效推理》是蔡天驰自己的，三套轮流出场 [0:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=38)。

直播形式比较自由：弹幕问题随时抛给主讲，主持人帮忙念问题，主讲只管表达，演示视频和答疑穿插着来 [0:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2)。开场先照 A 套 PPT 的顺序把产品、评测和场景顺一遍，讲者说这套幻灯片本身也没有太多内容，随后放出现场录好的演示视频。

### A1 智能溢出：333 个开放数学问题

A 套第一页的标题是一句断言：「LLM 的成功，可能已经溢出了大部分人类需求」[0:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=35)。页面上摆着三组数字：

- 1860–2025 年间，人类累计解决了 119 个被命名的开放数学问题。
- 2026 年截至 11 月，在 AI 辅助下直接解决了 149 个，累计数字来到 333 个。
- 45 个前沿科学研究测试中，AI 都找到了超越人类的最佳方法。

三组数字指向同一个结论：模型能力的增长已经越过了大部分日常需求的线。但这些「智能溢出」还没有落到普通人的工作和生活里，AI 很强，却没有让所有人都感受到普惠 [1:20](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=80)。非常专业的模型只有少数专家看得懂，对大多数普通人来说，那种「超级智能」仍然体验不到。

讲者把全双工全模态模型的定位放在这里：不靠解数学题那种超级智能立身，先把大家日常生活里会问的问题解决掉 [1:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=73)。这个选择决定了整场发布会的技术口味，后面的评测、演示和端侧推理都在回答同一个问题：怎样让智能真正用得上。

### A2 为什么大多数人没感受到

第二页把问题挑明：「但为什么大多数人未感受到『智能溢出』对生产生活的深刻改变？」[1:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=98)。

讲者先承认抽象世界已经被解决得不错。如果所有信息都变成文字，让模型在这个抽象世界里理解、生成，是没有问题的；数学问题本身就是纯抽象概念 [1:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=105)。

真实生活是另一回事，有两个特征：

1. **多模态组合**。人看到的东西、触碰到的事物、能用的工具，由多种模态拼在一起，这才是人能真实感觉到的东西 [2:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=124)。
2. **时间逻辑**。生活里的内容不会提前录好、连续发生；它随着讨论的推进，在时间推移中发生 [2:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=137)。

这两点合起来解释了「全模态 + 全双工」的必要性：视觉、听觉、语音缺一不可，交互必须沿着同一条时间轴持续进行。由此引出讲者真正关心的问题：怎样从抽象概念走向物理世界，在现场、在真实场景里帮人做点事 [2:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=155)。

### A3 贾维斯的影子与三条要求

第三页配了一张背影剧照，讲者说他不确定是不是从剧照里截的。所有人都希望有一个自己的贾维斯，像钢铁侠的贾维斯那样，很多事可以交给一个信任又强大的 AI 管家 [3:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=184)。

> 就像我们所有人都希望有一个自己的贾维斯对吧，一个信任又很强大的 AI 管家来帮我做很多东西。

这也是做这方面研究的人希望能达到的终极答案 [3:14](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=194)。「其实，这个梦想一直存在」，页面上把它拆成三条要求：

1. 随时存在、持续感知。
2. 掌握你的所有上下文，不必等你「给他翻译这个世界」。
3. 在工作和生活中给出流畅、心领神会、有默契的配合感。

三条要求分别对着三件事：长 session 的持续在线、多模态上下文的全量吸收、交互节奏上的默契。这三件事在后续章节里各有对应：全双工交互框架、OmniAgent-Flow、前后台协作。

### A4 预测未来最好的办法，就是亲手把它实现出来

这一页借用了上一届 TECHDAY 2025 的 NEXT Frontier 页面，标题是「预测未来最好的办法，就是亲手把它实现出来」[3:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=212)。讲者讲得快，说未来预测的一些方向前面已经展开过了，这一页只做承转。

承转的落点是：今年把全双工全模态模型再推出来一次，把预测变成可以上手的东西 [3:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=213)。

### A5 MiniCPM-o 5.5：边听边看边说｜边思考边行动

标题页把定位写成「MiniCPM-o 5.5 全球首个原生全双工全模态智能体模型」[4:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=245)。主标语是「边听边看边说｜边思考边行动」，旁边配三张终端界面图。三个标签各对应一块卖点：

- **全双工原生工具调用**：一边对话一边发起工具调用，结果还能在对话里接上。
- **100B 以下全模态 SOTA**：百 B 参数以内的全模态能力标杆。
- **移动端本地实时交互**：模型跑在移动端设备上，实时响应。

![A5 主视觉页：MiniCPM-o 5.5「边听边看边说｜边思考边行动」，以及全双工原生工具调用、100B 以下全模态 SOTA、移动端本地实时交互三个标签](images/frame-213.png)

讲者用不到一分钟补了版本脉络 [3:48](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=228)：

| 版本 | 时间 | 定位 |
|---|---|---|
| MiniCPM-o 2.6 | 2025 年 1 月 | 半双工全模态模型；当时市面上的全模态模型只有 GPT-4o 和面壁自己的 [3:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=233) |
| MiniCPM-o 4.5 | 2026 年 2 月 | 全球首个原生全双工全模态模型 [4:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=253) |
| MiniCPM-o 5.5 | 2026 年 12 月 | 把模型、智能体、工具调用、本地化部署集中做了一次大改版 [4:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=263) |

从 2.6 到 4.5 解决的是「能不能原生全双工」；5.5 把智能体和本地化部署一起收进来，能力面变宽 [4:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=272)。讲者认为这次大改版能把能力比较好地交到用户手上。

### 现场演示：三段 23 号现场录制的视频

讲者按捺不住要先放演示，说自己在活动现场看 demo 时直接被惊到了 [4:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=297)。

> 我参加活动的时候看 demo 直接惊呆了，这也太帅了。

他自己手头没带视频，就问黄思源有没有，思源答应找一下投屏给大家 [5:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=305)。等视频的间隙，讲者承认这几页 PPT 有点抽象：现场当天除了主会场论坛，还有软硬件设备可以上手，切水果这类体验观众可以自己玩。

演示视频开始播放时，主讲提醒弹幕先等一等，把视频看完再回答 [6:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=383)。三段视频分别对应后面会展开的三件事：

- 原生工具调用：现场对话里的查询、调用与执行。
- 视听主动提醒：记住一句话，在合适的时刻主动开口。
- 动态 UI 生成与修改：按口述需求做界面，再按反馈改版。

### 演示一：书店里的「小钢炮」

视频从一家书店门口开始：门口立着活动海报和好书推荐的黑板，里面的书架摆得很满，桌上还堆着不少新书 [5:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=356)。镜头对着一台被称为「书店小钢炮」的设备，用户先让它「帮我们一起看看都有什么」，再指着书说「你帮我查一下这本书主要讲了个什么故事」。

模型认出两本书并分别给出内容：

- 《我与地坛》是史铁生的散文，讲他年轻时双腿瘫痪后常去地坛公园散心，通过观察园中景物、回忆母亲慢慢思考 [6:45](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=405)。
- 《人间草木》是汪曾祺的散文集，写草木风物、旧人旧事和旅行见闻，文字清淡平和，充满生活情趣 [6:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=418)。

用户听到一半就说「我大概清楚了，不用说了」，让它直接介绍第二本；模型停下来接住了这句插话 [6:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=414)。接着用户交代一句「小钢炮帮我留意一下，如果看到有纪念品的话，记得提醒我一下」，模型应答「好的，我会帮你留意」「看到纪念品就提醒你吧」。

镜头继续往前，扫到右边书架下方挂着几个布袋，模型主动判断「像是书店的纪念品」并开口提醒「我看到了」[7:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=442)。这一段展示的是持续看、持续听，把一句任务记住，再在合适的时刻主动开口，无需用户再问一遍。

### 演示二：英语陪练读懂了伸懒腰

镜头切到英语陪练场景。开场是一句「先放下手机，我们开始上课」，老师问今天学了哪些单词 [7:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=451)。学生报出通勤是 commute，还记得 trade off 和 deadline，最后一个单词想不起来。

学生嘴里说着「不太记得怎么说了」，身体向后伸了个懒腰，没有报出单词。模型读懂这个动作，直接补出「这个单词是 stretch，就是伸懒腰的意思」[7:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=470)。

学生不想马上造句，要先看单词意思。模型讲 commute 指每天往返上班或上学，例句是 "I commute to work by subway every day." [8:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=481)。

中途讲者要喝水离开，学生也走开去拿水，回来时模型主动接上「你回来了，我们继续用这些单词造句吧」[8:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=513)。动作理解、语音交互和英语教学内容在同一段连续对话里完成，中间人离开一段时间，上下文也没丢。伸懒腰这个案例之后在 B8「一边听看说，一边思考和行动」页还会再出现。

### 演示三：番茄钟改版与智能家居

用户口述需求「我想做一个这种专注计时的 app，你有什么想法吗」[8:39](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=519)。模型给出「番茄钟计时 + 任务清单 + 简单数据统计」的设计，屏幕上随即出现番茄钟主界面和按钮，模型说「我这就安排做出来」。用户又补上数据统计和 AI 助手，模型一并答应「我也安排上」。

界面做出来后，同事凑过来看，嫌页面颜色有点淡 [9:14](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=554)。两个人你一句我一句商量：底色改成黑色，圆环改成绿蓝色，做成赛博朋克风格。最后用户把需求复述成一句清楚的指令：背景改成黑色、圆环改成绿蓝色、做成赛博朋克风格。

模型回述「赛博朋克风格的番茄钟主界面也改好了，黑色底配上霓虹光纹和渐变圆环，看起来挺酷的」[9:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=582)。从口述想法到出第一版界面，再到按意见改色改风格，整个过程没有画设计稿。

![演示「番茄钟改版」：模型按要求改出黑底、霓虹光纹和绿蓝渐变圆环的赛博朋克界面，字幕注明「赛博朋克风格的番茄钟主界面也改好了」](images/frame-578.png)

同一段视频后半段接到智能家居。用户交代「一会看到地上有垃圾的时候，记得提醒扫地机器人过来打扫」[9:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=597)。模型回应「好的，这就让扫地机器人开始清洁」，并播报「正在前往垃圾区域进行清扫」。清扫动作调用的是云端接口，讲者后来在答疑里补充了这一点。

最后是来客提醒。用户说「我朋友一会要过来，如果你看到他的话，就向他挥挥手吧」，模型回答「好的，等他进来，我们一起欢迎他」，随后主动感知来客 [10:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=613)。演示视频到此结束，随后直播转入弹幕答疑。

> [!NOTE]
> A 套幻灯片里出现的演示片段（设计稿填色、商品记录、空气炸锅主动提醒、伸懒腰）来自 MiniCPM-o 4.5 时代。本章三段视频是 12 月 23 日现场用 5.5 实录的，伸懒腰是同一案例在新一代上的复现。5.5 新拿出的是「边思考边行动」与智能体、原生工具调用这几块能力，后续章节的对照案例会按讲者原话标明属于 4.5 还是 5.5。

## 发布答疑、能力评测与三大核心技术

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

## 三场景演示与「合二为一」

演示环节用三个日常场景看 MiniCPM-o 5.5 能接住什么任务：游戏搭子、睡前管家、点菜帮手。页面 A9 把三者并排成三栏，每栏标注一组能力 [24:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1492)。

![A9 三场景页：游戏搭子（动态视觉 + 快速工具调用）、睡前管家（物体定位 + 动态 UI 交互）、点菜帮手（原生记忆 + 智能 UI 交互）](images/frame-1707.png)

### A9 三场景页：三种能力组合

| 场景 | 页面标注的能力 | 对应演示 |
|---|---|---|
| 游戏搭子 | 动态视觉 + 快速工具调用 | 语音切水果 |
| 睡前管家 | 物体定位 + 动态 UI 交互 | 关电视、查窗户、教 carpet |
| 点菜帮手 | 原生记忆 + 智能 UI 交互 | 读菜单、记忌口、算预算 |

同一套模型覆盖「实时视觉 + 工具/UI 操作 + 记忆」三种组合。三个演示结束后，讲者的说法是：模型有一些特征能力，能够匹配上一些任务，他们简单做了一些这样的场景 [28:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1726)。

### 演示一 · 语音切水果：连续改口

用户用语音连续换指令，模型每一轮都按新条件重新切：

- 「切西瓜」，画面切成只切西瓜 [25:15](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1515)
- 「只切葡萄」，中间还改口重说了一遍 [25:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1522)
- 「只切红色的水果」[25:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1531)
- 「只切绿色和黄色的水果」，模型回「收到」[25:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1542)
- 「停一下」，画面直接给出结果 [25:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1556)

整段由模型自己调工具完成 [25:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1558)。前台模型一直在看视频、一直在和人聊天，切的动作交给工具调用；回答人的问题的是前台模型这一部分。视频流不停，人可以在模型执行途中随时改口，这是游戏搭子这一栏要的「动态视觉 + 快速工具调用」。

### 演示二 · 睡前管家：看到物体，也操作 UI

- 用户：「我现在想去睡觉，你可以帮我看看睡觉之前还有哪些事情要做吗？你可以帮我都指出来」[26:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1591)
- 模型逐条指出：睡觉前记得把电视关了，再检查一下窗户有没有关好 [26:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1596)
- 随后是「都已经做好了」的回应 [26:39](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1599)
- 用户：「睡觉前我想再学一个英语单词，你有没有想要教我的呀？」[26:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1603)
- 模型给出 carpet：地毯的意思，并造句 "I like to sit on the carpet and read before bed." [26:49](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1609)
- 用户跟读 "Carpet" [26:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1614)

一轮对话里同时出现物体定位（电视、窗户、地毯）与 UI 交互（确认状态、给例句），对应三场景页上的「物体定位 + 动态 UI 交互」。

### 演示三 · 点菜帮手：读菜单、记条件、算账

- 用户给出条件：正在点菜，不吃生的、不喝酒，预算 50 美元，问「这一页上我能吃哪些」[27:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1631)
- 模型按菜单筛选：不吃生食可选炸鱿鱼 21 美元、蟹饼 28 美元，两者都符合预算 [27:21](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1641)
- 金枪鱼塔塔和生蚝是生食，模型建议避开 [27:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1645)
- 用户点一份蛤蜊浓汤和一份家常沙拉，让模型记一下 [27:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1653)
- 模型记账：蛤蜊浓汤 13.5 美元，家常沙拉 13.5 美元，合计 27 美元 [27:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1661)
- 用户回问：一开始说的预算是多少、还有什么忌口 [27:46](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1666)
- 模型答：预算 50 美元，忌口是不吃生食、不喝酒 [27:53](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1673)
- 再问已经花了多少、还剩多少：花了 27 美元，还剩 23 美元 [28:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1680)
- 用户问第一页上能吃的熟食：炸鱿鱼和蟹饼，价格分别是 21 美元和 28 美元 [28:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1691)
- 模型判断剩下的 23 美元只够买炸鱿鱼，蟹饼 28 美元不够 [28:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1704)
- 用户加一份炸鱿鱼：21 美元，目前已点三道，合计 48 美元，还剩 2 美元 [28:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1715)
- 最后用户要求「帮我用英文点一下单」[28:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1717)

菜单内容在一页图片上，模型靠原生记忆记住已点菜品、忌口与预算，跨多轮追问不丢数字，对应点菜帮手这一栏的「原生记忆 + 智能 UI 交互」。

### 演示答疑：模型能力边界

演示结束后讲者现场收问题 [28:58](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1738)，下面按主题归并。

**审美**

- 有人问前台模型的审美能力怎么样 [29:10](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1750)。
- 讲者说审美很抽象、很主观，只能说很可能和其他动态模型类似，不确定是否符合每个人的预期 [29:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1772)。

**3D 识别**

- 模型还是视觉模型，识别本质是 2D 图片，没有原生 3D 识别 [29:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1794)。
- 如果 2D 图片描述的是一个 3D 物体，他们还没测过，但相信能看出来 [30:06](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1806)。

**声纹**

- 是不是主用户的声纹，由 ASR 部分识别，依赖多模态信息 [30:27](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1827)。
- 这类能力由模型在训练中自己学到，没有额外做规则方式 [30:36](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1836)。

**图片与视频**

- 图片理解、视频理解都可以，放个图片或视频就能理解 [30:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1851)。

### 演示答疑：端侧部署、sub-agent 输入与思考 budget

**端侧部署**

- 问的是部署到端侧需要什么平台和框架 [30:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1854)。
- iPad 上跑的是他们自己推的 llama.cpp-omni [31:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1862)。
- 端侧上 vLLM-Omni 应该也可以，现场请志鹏确认；回答是应该很快 [31:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1871)。

**sub-agent 的输入**

- 问的是被启动的 sub-agent 能拿到哪些输入，原始图像还是 ASR 结果 [31:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1886)。
- 在那个时间点，可以认为它拿到「当前 KV + 一个请求」；也可以自己改成只给某些内容 [31:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1903)。
- 可以给语音等原始输入，通常以前台模型的标准方式来调用它 [32:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1921)。
- 并没有把所有东西都留给后台，更多还是前台调用 [32:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1933)。

**思考链长度**

- 不需要每个回合都特别短，这里做了一个区分 [32:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1944)。
- decode 的 token 很长确实耗时；每个 trunk 里可以设 budget，发现超时就把思考量设少一点 [32:41](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1961)。
- 每个回合、每个 trunk 可以少输出一点思考；用 3 秒的 trunk 拼成一个长思考去完成一次调用 [32:51](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1971)。
- 不必每个回合把所有内容输出完才进下一回合，否则前后台一起卡住 [33:05](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1985)。

### 演示答疑：工具延迟、本地 Skydive 与前后台拆分

**工具延迟**

- 有人问游戏搭子是本地推理，整个工具调用能控制在多少毫秒 [33:12](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=1992)。
- 当前演示是云端推理、网页版；本地推理也可以做 [33:23](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2003)。
- 延迟没测过，可能几十 ms；工具调用本身不是模型做的，快慢取决于所用工具 [33:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2018)。
- 工具好就快，本地再布一个工具更快；工具慢就慢，推荐用比较快的 [34:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2042)。
- 比较好的工具几毫秒、100 ms 以内应该都能达到 [34:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2051)。

**本地 Skydive 的感想**

- 做模型时没预期会出现 Skydive 这种形态，当时还担心大家怎么理解 [34:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2070)。
- 现在出来之后反而比较好讲，本地实现一个 Skydive 还便宜 [34:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2082)。

**重复提问**

- 对同一问题会有一定重复，可以通过提示词再次精简 [34:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2092)。

**前后台拆分**

- 问前台模型和后台思考模型能不能拆开来用，本质上是拆开的 [35:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2124)。
- MiniCPM-o 5.5 是前台，后台谁来服务这个 agent 可以自己选，别家模型、云端 API 都行 [35:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2135)。

### A8 回翻：OmniAgent-Flow 的「发起与回收」

屏幕翻回 A8「核心技术」页，讲者说先把这一页「翻译」一下 [35:44](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2144)。

- OmniAgent-Flow 在原有的全双工实时交互里，多了一个任务的发送 [35:59](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2159)。
- 多出来的正是任务的「发起」和「回收」[36:04](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2164)。
- 发起、回收之后由谁来响应可以配置，可以任意更改 [36:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2171)。

> 它就是在原有的这个 O 的实时交互里面，多了一个这个任务的发送，那个发起和那个回收。所以其实你发起回收之后，谁来响应这个东西是可以配置的，是可以任意更改的。

**memory 与上下文压缩**

- 有人问有没有 memory 设计，是不是对之前对话的上下文做压缩 [36:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2184)。
- 讲者说可以通过 agent 来实现压缩，但原生是没有的 [36:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2191)。
- 原生 KV 本身设计得比较长，预期支持几十分钟的实时前台服务；几天之前的问题一般问得少，几十分钟够用 [36:52](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2212)。

**长期记录**

- 要长期记录，可以做成 agent 的方式，让后台把关键内容存下来 [37:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2222)。
- 比如 RAG 一类方法，把它存下来 [37:06](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2226)。

这一轮问答里，讲者也提到第一个 PPT 已经讲了十几分钟，后面要讲快一点 [37:29](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2249)。

**端侧是长期 session**

- 有人问端侧是 request-server 形式还是本地，跟现在的端侧 AI 助手有没有差别 [37:44](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2264)。
- 讲者说它是长期 session 的形式 [37:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2277)。
- request-response 是把攒了 10 分钟的问题一次发过去，再等识别和回答 [38:09](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2289)。
- MiniCPM-o 5.5 整体是持续交互，端侧也持续交互、持续在线，才能像 Skydive、GPT-Live 那样实时回复 [38:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2305)。

### A9 回翻：场景信息也是数据

画面翻回 A9 三场景页 [38:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2313)。讲者把话头收回来：刚才讲的是模型带着这些场景信息做工具调用，做了几个例子。结论落到下一页：Skydive 和 GPT-Live 合二为一，并让这件事发生在比较小的端上。

### A10 合二为一：执行人与交互前台

![A10「合二为一」：SkyDive 的执行能力与 GPT-Live-1.2 的交互能力合成端侧设备上的同一个模型](images/frame-2325.png)

A10 把结论写成一条公式：**SkyDive + GPT-Live-1.2 → 端侧设备**（A10 页原文写法，正文统一写 Skydive）。讲者先声明这段是个人看法：

> 这是一家之言哈，我自己的看法，也不代表公司的看法。

- **Skydive 是执行人**：仔细看没有对外交互；用户提问题、提要求、下各种命令 [39:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2351)。
- 它自己用 computer use 去执行，执行里面没有回答 [39:18](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2358)。
- **GPT-Live 是交互面**：和前台交互、和大家聊天 [39:24](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2364)。
- 汇报「看到了什么」「做了什么工作」[39:31](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2371)。
- 两个模态是分开的 [39:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2375)。
- **MiniCPM-o 5.5 把两者统一**：前台模型和大家对话、回答 [39:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2382)。
- 同时它能通过工具/agent 的方式执行大家给的命令，得到比较好的执行 [39:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2390)。

### A11 拼图页：更多现场

A11 是「无限场景 新鲜应用 更多想象」的拼图页，讲者一句带过：这是一个展望 [39:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2394)。拼图把能力从个人日常的游戏搭子、睡前管家、点菜帮手，扩展到家庭、医院、制造业等现场。

讲者说完「大概是这样」，A 套演示内容就收尾了 [39:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2397)。

### A12 结束第一套 PPT

「THANKS!」页收尾，A 套 PPT 到此结束；讲者紧接着说「我先结束共享，我们开第二个」[40:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2401)。

## 从前沿看差异：多模态演进与 OmniAgent-Flow

第二套幻灯片的标题是《全双工全模态模型前沿技术》，署名余天予（面壁智能多模态首席研究员），这一场由蔡天驰代讲，先讲模型部分 [40:32](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2432)。讲法是从一条演进线切入：图文对齐、图像推理、视频理解、实时视听对话，一路走到视听全双工，再回到 5.5 在交互流上新增的东西。

### 多模态能力演进：五个阶段 (B2)

讲者开场先点了一句：模态其实一直在提升，从图像到视频，再到实时视听对话 [40:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2456)。页面「多模态能力演进」把这条线切成五段，每段配一张代表图和一道具体任务：

| 时间 | 阶段 | 代表模型 | 页面上的任务 |
| --- | --- | --- | --- |
| 2021 | 图文对齐 | CLIP | 按描述匹配小狗照片 |
| 2023 | 图像推理 | GPT-4V、LLaVA | 剪断绳子会发生什么 |
| 2024 | 视频理解 | Gemini 1.5 Pro、MiniCPM-V 2.6 | 黑车在前进还是倒车 |
| 2024–2025 | 实时视听对话 | GPT-4o、MiniCPM-o 2.6 | 看着学生讲几何题 |
| 2026.02 | 视听全双工 | MiniCPM-o 4.5 | 边讲边看白板上的新笔画 |

五道任务各考一样东西：图文对齐考「这张图和这句话配不配」，图像推理考常识加因果，视频理解考跨帧的时序，实时视听对话考连续输入下的一问一答，最后一行考的是输出同时进行时、输入还能不能继续进来。

讲者对着表补了时间线：2024 年那会儿还是半双工 [41:03](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2463)，2025 年初能拿出来的也只有 MiniCPM-o 2.6 这一类。前四段共享同一个工作方式：先有输入，再有输出；任务能成立，靠的是「看一眼、答一句」的离线模式。最后一格 2026.02 的 MiniCPM-o 4.5 是全球首个原生全双工全模态模型，「边讲边看白板上的新笔画」要的是：模型话还没说完，画面里出现的笔画就已经被接收。

### Omni-Flow：视听输入和语音输出在同一条时间轴 (B3)

这一页的标题是「如何让模型边看、边听、边说？」，副标题把 Omni-Flow 拆成三句话：

- **同一条时间轴**：视觉与听觉输入、语音输出排在同一条时间轴上，页面横轴刻度 0–7 s。
- **说话时仍然能看、能听**：上一句话还在播放，这一秒里新出现的画面和声音已经能接收。
- **决定此刻要不要开口**：可以保持安静，可以继续解说，也可以根据场上新动作调整解说。

这套 Omni-Flow 是 4.5 版本的系统图 [41:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2477)。

![B3 Omni-Flow 系统图：视听输入与语音输出放在同一条 0–7 s 时间轴上，说话时仍能看、能听，并自行决定此刻要不要开口。](images/frame-2473.png)

图上的结构分三段：左边 Multimodal Encoders 编码视听流，中间 Full-Duplex Omnimodal LLM（带 Multimodal System Prompt），右边并列三路语音解码 —— Streaming Flow Matching Decoder、Streaming Speech Token Decoder、Interleaved Speech Token Decoder；底部横轴是 0–7 s 的时间轴，输入块与输出块落在同一把尺子上。

把这三句话和半双工对照，差别落在三处：

| | 半双工（轮次制） | 全双工（时间轴制） |
| --- | --- | --- |
| 输入与输出 | 先收完输入，再开始输出 | 输入和输出在同一条时间轴上，可以重叠 |
| 说话时 | 顾不上接收新信息 | 上一句还在播，这一秒的画面和声音照样进来 |
| 什么时候开口 | 由轮次决定 | 模型自己判断此刻要不要开口：安静、继续解说、或调整解说 |

讲者口述的数据流：视频、音频每秒切一个 trunk 进来 [41:33](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2493)，模型理解后生成，文本与语音 token 交给 TTS（token-to-wave），生成真正的 wave 播放出来。1 秒一个 trunk 的节拍，是后面工具调用为什么必须跨时间片的根源。

时间轴上每一格都是 1 秒；输入块与输出块对齐到同一刻度，「要不要开口」就成了每秒都可以重算一次的决定。

### 4.5 的两个演示：实时感知设计稿与商品 (B4)

「边看、边听、边说」页放了两个片段，讲者两次强调都是上一代 MiniCPM-o 4.5 的模型 [42:35](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2555)。

演示一 · 设计稿。用户指令是「你描述一下这个设计稿有什么建议可以告诉我」[41:59](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2519)。画面里的设计稿在变，模型的解说跟着变：「你看他正在给这个形状填色呢」、「这个线条好可爱呀，我猜他是不是在设计一个新角色呀」、「你看他又加粗了线条」。用户没有追问「填色了吗」「加粗了吗」，模型在上一句还在播的同时接住新笔画，再决定下一句说什么。

演示二 · 记录商品。指令「实时记录我拿取的商品名称还有价格」[42:17](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2537)，模型看着镜头里的货架，报出「好的，奥利奥四块」。镜头走到哪件商品，记录就跟到哪件。

| | 设计稿 | 记录商品 |
| --- | --- | --- |
| 用户指令 | 「你描述一下这个设计稿有什么建议可以告诉我」 | 「实时记录我拿取的商品名称还有价格」 |
| 画面变化 | 形状被填色、线条被加粗 | 镜头跟着拿取的商品走 |
| 模型行为 | 边看边评，解说随画面更新 | 报出商品名与数量「奥利奥四块」 |
| 体现的能力 | 说话时仍能看，按新动作调整下一句 | 实时视觉辨认 + 持续记录 |

这两段里模型只做了「边看边说」：口播里没有出现模型动手改设计稿、或动手写记录的动作。5.5 要补的「行动」就落在这个缺口上。

### 视听主动提醒：空气炸锅的三段时间轴 (B5)

「视听主动提醒」页用一段演示的三帧讲清楚主动提醒 [42:50](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2570)：

| 演示时间 | 谁在做什么 | 内容 |
| --- | --- | --- |
| 00:21 | 用户提要求 | 「空气炸锅如果叮了的话，记得告诉我」 |
| 00:28 | 空气炸锅响铃 | 「叮——」 |
| 00:30 | 模型主动开口 | 「哎，注意，空气炸锅响铃啦！」 |

页面的图注是：用户没有再提问，模型根据视听信号主动提醒。从 00:21 到 00:30 的 9 秒里，模型要在同一条时间轴上对上两样东西——那句口头约定，和 00:28 的一声铃声。用户全程没开口，「要不要说话」这一步由模型自己判定。

把 B3 的三句话放回这三帧：同一条时间轴让 00:21 的约定和 00:28 的铃声落在同一把尺子上；说话时仍能看能听，让模型在安静的 7 秒里也一直收着画面和声音；决定此刻要不要开口，就是 00:30 那一下。

这一页和 B4 排在一起，讲的是同一套机制的两种用法：B4 是用户给了指令后跟着画面答，B5 是用户没再提问、模型根据视听信号自己触发。后面 5.5 设计 OmniAgent-Flow 时，「判定此刻要不要开口」这个动作从对话扩展到了工具调用。

### 真实在场：从多模态感知到高效调动 (B6)

下一页只放一句话：「智能需要走向『物理世界』，更要实现『真实在场』」[43:00](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2580)。下方三格是递进关系：

- **多模态感知**：先能看和听。
- **持续在场**：再做到一直在线。
- **高效调动**：最后才是需要时把能力调起来，把事情做掉。

B3–B5 覆盖的是前两格：同一条时间轴上的看听，加上随时开口。第三格对应的能力要到 B9 的 OmniAgent-Flow 才出现。三格的顺序也不能换：先有感知，才谈得上在场；在场了，调动才有对象。

### 5.5 的标语：边听边看边说，边思考边行动 (B7)

页面写的是 MiniCPM-o 5.5 ——「全球首个原生全双工全模态智能体模型」，主标语「边听边看边说｜边思考边行动」。

| 标语里的半句 | 对应版本 |
| --- | --- |
| 边听边看边说 | MiniCPM-o 4.5 已能做到 |
| 边思考边行动 | MiniCPM-o 5.5 新增 |
| 全球首个原生全双工全模态智能体模型 | 5.5 的完整定位 |

讲者指着页面左右对照：左边是上一版本 MiniCPM-o 4.5 能做到的「边听边看边说」[43:08](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2588)，右边是 5.5 补上的「边思考边行动」，在听说看的同时还能思考和行动。两代的分工可以压成一句话：4.5 把交互从半双工推到全双工，5.5 在全双工之上加了思考与行动。「智能体模型」这四个字落在后半句上：思考与行动都在全双工时间轴的内部发生，具体机制就是 B9 的 OmniAgent-Flow。

### 伸懒腰案例：没有开口，动作就是提示 (B8)

页面标题「一边听看说，一边思考和行动」，案例编号「05 一起学习」，视频时间轴三帧：

| 演示时间 | 发生了什么 |
| --- | --- |
| 00:13 | 学生想不起单词 |
| 00:18 | 学生伸了个懒腰，拿动作当提示 |
| 00:21 | 模型「边讲边写」，说出「这个单词是 stretch，就是伸懒腰的意思。」 |

讲者在这一章没有展开这段视频，只点了一句「刚才是不是放过了」就翻过去 [43:30](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2610)（同一案例在第一套的英语陪练演示里出现过）。

| | 半双工 | 全双工 |
| --- | --- | --- |
| 等什么才能反应 | 要等用户开口说出「我伸个懒腰，你猜这是什么词」 | 不必等用户开口，画面里的动作就是提示 |
| 00:18 那一帧 | 单看这一帧，没有后续语音，接不上 | 触发 00:21 的主动回答 |

这段对照说明了全双工的必要性：让模型开口的线索可以只是一个动作，不一定是一句说出口的指令。用户在 00:13 到 00:21 之间没有说任何引导语，模型看的是「人卡住了、身子在动」这组视觉信号。

### OmniAgent-Flow：在交互流里多出任务的发起与回收 (B9)

从 Omni-Flow 到 OmniAgent-Flow，多出来的能力是工具调用 [43:43](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2623)。四个要点：

1. 全双工原生工具调用
2. 语音生成优先
3. 跨时间片工具调用
4. 返回结果异步利用

![B9「从 Omni-Flow 到 OmniAgent-Flow」：全双工原生工具调用、语音生成优先、跨时间片工具调用、返回结果异步利用四个要点。](images/frame-2613.png)

Omni-Flow 的数据流里原本只有看、听、说；OmniAgent-Flow 在同一个流上多出两类事件：任务的发起、任务的回收 [43:54](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2634)。「原生」两个字指的就是这个位置：工具调用在同一份数据流里产生，和看、听、说共用每秒的预算。

工具调用如何融进数据流，讲者的解释分四步：

- **在数据流里看得见时间点**：回到原来 Omni-Flow 的那条数据流，能看出什么时间点需要调用工具，以及任务的发起与回收。
- **输出预算是有限的**：每一秒的输出仍然有上限 [44:11](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2651)，这个 1 秒的 trunk 里还要同时说话、理解画面与声音、跑 TTS，留给工具调用的额外空间不会是无限的。
- **一个请求分到多个时间片**：每秒只输出一点，多个时间片各自持续地输出，拼成一个完整请求之后再发出去，然后才执行工具调用 [44:42](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2682)。
- **时间片优先给语音**：语音是当前和用户的交流，剩下的时间再拿去做思考与工具 [45:28](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2728)。

> 「一个工具的这个请求，是可以分多个 trunk 去实现的。」[44:14](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2654)

这样切分的直接好处是前台不卡住：模型不会因为要生成一个工具任务就停止响应，在发请求、等结果的同一段时间里，前台仍在持续交互、接收信息 [45:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=2702)。工具返回的结果走异步回收，不回插到正在说话的那一个时间片里。

把「每秒 1 个 trunk」当预算单位看，一个时间片内的先后顺序是：听懂这一秒的视听输入 → 决定此刻要不要说 → 语音生成（优先）→ 若有剩余，再分给思考，或者接着写一个还没写完的工具请求。跨时间片的请求在时间轴上摊开，大致是下面的样子（N 由请求长度决定）：

| 时间片 | 语音 | 剩余预算 | 请求状态 |
| --- | --- | --- | --- |
| 第 1 秒 | 先说 | 写下请求的第 1 段 | 未完成，不发出 |
| 第 2 秒 | 先说 | 写下第 2 段 | 未完成，不发出 |
| …… | 先说 | 继续写 | 未完成，不发出 |
| 第 N 秒 | 先说 | 写最后一段 | 完整，发出并执行工具调用 |
| 之后若干秒 | 照常交互、接收输入 | —— | 结果异步返回、异步回收 |

这张表对应的正是讲者那句话的两层意思：时间片的剩余空间有限，所以请求要分段写；前台在分段期间维持正常交互，所以模型在等工具的时候仍然是在的。

## 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus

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

## 端侧内存墙与 LES 前瞻专家调度（LES 1.0）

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

## LES 2.0：全链路推理优化与三端部署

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

## 社区实测与收尾答疑

第三套 PPT 翻回「三端场景」页之后，共享窗口退回桌面，幻灯片到此为止。剩下的时间交给自由答疑和一段社区同学做的实测：开源放到哪一步，用开源模型加工程能不能复刻 Skydive 这类电脑操作 agent，以及同样的事放到手机端怎么落地。

### 开源节奏与「看不到 Skydive 的实现」

有弹幕问宠物 ID 识别、行为识别、异常事件检测的准确率。讲者的答复是这类需求太垂直，团队不可能提前把每个方向都测一遍，这块要靠大家拿 API 自己试 [1:43:01](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6181)。前面有人问音乐识别，也是同一个道理：团队不是每个领域都了解、都测过，这类细分方向的准确率只能由提问的人自己测。

开源进度上，API 现在已经开放；模型和推理代码还在「非常用心地整理」，会尽快放出 [1:43:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6218)。这段时间共享窗口先切回 B9「从 Omni-Flow 到 OmniAgent-Flow」，随后变成空白，讲者边等边答。

直播里还约了一场后续分享：这周六在 B 站继续请面壁的同事来讲工作，让大家更好地了解这些技术和模型 [1:43:57](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6237)。

弹幕想让讲者讲讲 Skydive 的实现细节。讲者先说明这块属于自己正在做的工程和研发，不好展开 [1:44:13](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6253)；理由很直接：面壁也看不到对方的代码。

> 我们也没办法……现在看到 Skydive 具体的这个实现的逻辑。[1:44:25](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6265)

### 纯工程 + 开源模型能复刻到哪一步

问答里出现一个假设：拿现有开源模型做足够工程化，能不能达到 Skydive 类似的效果。讲者的回答是「其实是可以的」，切水果这类效果已经有同学做出来 [1:44:34](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6274)。

如果换成全双工全模态的 MiniCPM-o 5.5 去复刻，他认为更简单 [1:47:16](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6436)。一种拼法是：现有工程里接一个 AI 模块、一个视觉模块、一个 Agent 模块，只满足「操作电脑」这套逻辑，完全可行。讲者随即划了条线：能拼出类似效果，不等于原工作简单。

> 天然认为 Skydive 是一个很简单的工作……如果这样的话，可能是很看轻别人。[1:47:22](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6442)

他自己的说法是「勉强实现是可以的」，团队不满足于停在勉强实现这一步 [1:47:49](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6469)。他也相信这个方向上还会有很多好东西陆续出来，只是眼下阶段，用现成工程和算法拼出一个能跑的东西，可行性已经被社区验证了。

### 社区实测：一句话逛 Aqara 官网，产品整理进备忘录

讲者放了一段社区同学的实测，先声明这只是一次简单分享：这位同学基于云端 API 自己接了调用，视频约 1 分钟 [1:45:07](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6307)。视频里只有一句语音指令：「打开谷歌浏览器，Aqara 智能家居官网，看一下产品中心里都有哪些产品，然后全部整理到我的备忘录里」。

从录屏看，整条链路是：拉起 Chrome → 输入网址 → 处理弹出的「您的连接不是私密连接」证书拦截 → 进入 aqara.com/prodCenter → 在产品中心里逐类翻看智能开关面板、集控屏、智能网关、Aqara 优选等页面 → 打开备忘录新建笔记。中间的提示页、导航点击和页面读取都由模型自己处理，没有人接手 [1:46:29](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6389)。

![社区实测：一句话让 AI 逛 Aqara 官网，把官网产品按类别整理进备忘录；顶部显示「正在聆听 MiniCPM-o 5.5 · 实时听看中」。](images/frame-6372.png)

镜头转到 macOS 备忘录：新建的 Aqara 产品整理笔记已经按【安防监控】【智能门锁】【智能开关与生活电器】【全屋环境与照明】【Aqara 优选与生态合作】五类分好，条目里列着智能门锁 C2 / C100 / E1 / A1 Wi-Fi 版、联动摄像头 T1、网关 M1 / M2、空调伴侣等。

讲者的解读是：整个过程由 MiniCPM-o 5.5 做所有调用，开头只有一句问题，后面的逻辑全部由它自己解决 [1:46:37](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6397)。问到具体怎么搭的，他说「应该是 O 来调用一个 agent」，整体由它跑通。这段是社区同学帮忙做的，讲者的评价是「超出我们的想象」。

### 收尾答疑：花销、Skydive 加速与手机端

有同学试了语音和口音识别相关的接口，怀疑计费单位有问题；讲者说有些提示词可能还没调好，建议再试一下 [1:48:06](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6486)。

API 持续调用一天要花多少，讲者答「还真不知道」[1:48:02](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6482)。弹幕反馈 Skydive 的 API 消耗很快，充的会员用一两次就花完，讲者也承认花销比较高。对照之下，端侧本地部署不花钱，也不会有云端那套计费单位、额度之类的麻烦。

被问到 MiniCPM-o 5.5 会不会让 Skydive 加速，讲者说会，针对这类场景可以做一些优化，速度能快很多 [1:48:56](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6536)。至于有没有专门做 Computer Use 的模型，答案是 MiniCPM-o 5.5 直接来操作，或者由它去调用一个 agent。

弹幕追问手机端是不是也能这样实时控制。讲者的回答是：纯端侧跑会慢一点、卡一点 [1:49:38](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6578)。用云端 API 会更方便，而且云 API 不限于官方，开源之后可以自己部署自己的云 API，自己用就 OK。讲者也提到 Skydive 这类东西好用但比较贵，期待有更好的同时价格也很普惠。

直播已过凌晨一点，主持感谢蔡天驰和思源参加直播，并请大家期待面壁新模型的开源 [1:50:26](https://www.bilibili.com/video/BV1u7SjzzEvm/?t=6626)。
