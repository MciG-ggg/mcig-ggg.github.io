---
title: vLLM小课堂（二十七）：MiniCPM-o 5.5, 震惊到眩晕瘫坐，史上最强全双工全模态模型，本地版skydive全链路详解
timestamp: 2026-12-26T20:00:00+08:00
series: vLLM小课堂
tags: [课内, vLLM小课堂]
description: 面壁智能蔡天驰拆解 MiniCPM-o 5.5：原生全双工全模态的 Omni-Flow 到 OmniAgent-Flow 前后台协作与 AgentBus，以及让 35B-A3B MoE 在 iPad/iPhone 上实时跑起来的 LES 2.0 端侧推理优化。
source_url: https://www.bilibili.com/video/BV1u7SjzzEvm/
toc: false
draft: false
---

```cardlink
url: https://www.bilibili.com/video/BV1u7SjzzEvm/
title: "vLLM小课堂（二十七）：MiniCPM-o 5.5, 震惊到眩晕瘫坐，史上最强全双工全模态模型，本地版skydive全链路详解"
description: "面壁智能蔡天驰讲 MiniCPM-o 5.5：全双工全模态的产品演示、OmniAgent-Flow 前后台协作、AgentBus 消息总线，以及 LES 1.0 / LES 2.0 端侧推理优化。"
host: bilibili.com
image: http://i0.hdslb.com/bfs/archive/12f099c0bbf2fd0ef984a470313eb50030ab2381.jpg
```

MiniCPM-o 5.5 要解决的问题是：模型能不能像人一样，边听边看边说，同时在后台思考和调用工具，并且把这一切塞进手机和平板。这篇讲义按直播的三套分享顺序走：先用「智能溢出」和现场演示说明为什么要做全双工全模态；再从 Omni-Flow 讲到 OmniAgent-Flow，讲清前台模型、AgentBus 和后台智能体怎样分工；最后拆 LES 1.0 的前瞻专家调度和 LES 2.0 的全链路推理优化，看 35B-A3B MoE 怎样在 iPad 上全双工实时交互。

## 章节

- [第 1 章 开场与演示：从「智能溢出」到全双工全模态](<第 1 章 开场与演示：从「智能溢出」到全双工全模态>) — LLM 的能力已经溢出，为什么大多数人还没感受到；MiniCPM-o 5.5 的定位与三段现场演示
- [第 2 章 发布答疑、能力评测与三大核心技术](<第 2 章 发布答疑、能力评测与三大核心技术>) — 开源节奏、工具调用的前后台形态、35B-A3B 结构、A7 评测分数与 OmniAgent-Flow / DuFlex / LES 2.0 三根支柱
- [第 3 章 三场景演示与「合二为一」](<第 3 章 三场景演示与「合二为一」>) — 游戏搭子、睡前管家、点菜帮手；语音控制切水果；Skydive + GPT-Live-1.2 合到端侧设备
- [第 4 章 从前沿看差异：多模态演进与 OmniAgent-Flow](<第 4 章 从前沿看差异：多模态演进与 OmniAgent-Flow>) — 从图文对齐到视听全双工的五阶段；Omni-Flow 的时间轴；从 Omni-Flow 到 OmniAgent-Flow 多了哪一步
- [第 5 章 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus](<第 5 章 前后台协作：DuFlex、CPM-o Desktop 与 AgentBus>) — 前台持续对话、后台并行执行；AgentBus 的消息类型、KV 共享、长任务、低功耗对比
- [第 6 章 端侧内存墙与 LES 前瞻专家调度（LES 1.0）](<第 6 章 端侧内存墙与 LES 前瞻专家调度（LES 1.0）>) — 12 GB 设备内存里的 MoE；为什么耗时在两次同步之间；复用下一层 Router 做预读；命中率与消融实验
- [第 7 章 LES 2.0：全链路推理优化与三端部署](<第 7 章 LES 2.0：全链路推理优化与三端部署>) — 四层流水线；P/D 两阶段预读、预读容错、多级缓存、层间并行、剪枝、算子重构、NPU/GPU 异构；iPad 原型
- [第 8 章 社区实测与收尾答疑](<第 8 章 社区实测与收尾答疑>) — 一句话让 AI 逛 Aqara 官网并整理进备忘录；Skydive 对比、API 成本、端侧隐私与开源时间
