---
title: 第 3 章 三场景演示与「合二为一」
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 三场景演示（游戏搭子、睡前管家、点菜帮手）与语音切水果，最后把 Skydive + GPT-Live-1.2 合到端侧设备。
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

## 第 3 章 三场景演示与「合二为一」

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
