---
title: 第 8 章 社区实测与收尾答疑
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 一句话让 AI 逛 Aqara 官网并整理进备忘录的社区实测，以及 Skydive 对比、API 成本和端侧部署的收尾答疑。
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

## 第 8 章 社区实测与收尾答疑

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
