# DeepSDF 论文阅读笔记

> Park et al., *DeepSDF: Learning Continuous Signed Distance Functions for Shape Representation*, CVPR 2019. [论文原文](https://arxiv.org/pdf/1901.05103)

## 1. 研究问题

如何连续表示三维形状，并由局部观测恢复完整几何？点云缺乏表面拓扑，网格拓扑不规则，密集体素的存储量随分辨率立方增长。

## 2. 核心方法：连续隐式表示

符号距离函数（SDF）：内部为负，外部为正，表面为零。共享解码器（MLP）输入形状隐变量 $z_i$ 和查询坐标 $x$，输出距离：

$$
f_\theta(z_i,x)\approx \mathrm{SDF}_i(x),\qquad
\mathcal S_i=\{x\in\mathbb R^3:f_\theta(z_i,x)=0\}.
$$

## 3. Auto-Decoder：训练与推理

**训练（公式 9）**：为每个物体初始化隐变量，联合学习网络参数 $\theta$ 和隐变量 $z_i$。

$$
\min_{\theta,\{z_i\}}\sum_i\left[\sum_j\mathcal L(f_\theta(z_i,x_{ij}),s_{ij})+\frac{\|z_i\|_2^2}{\sigma^2}\right].
$$

其中 $s_{ij}$ 为真实 SDF；截断 L1 损失（公式 4）侧重表面附近；高斯先验约束隐变量。

$$
\mathcal L(a,b)=|\operatorname{clip}(a,-\delta,\delta)-\operatorname{clip}(b,-\delta,\delta)|.
$$

**推理（公式 10）**：固定 $\theta^*$，利用已观测样本 $X$ 求最大后验估计（MAP）。

$$
z^*=\arg\min_z\left[\sum_{(x,s)\in X}\mathcal L(f_{\theta^*}(z,x),s)+\frac{\|z\|_2^2}{\sigma^2}\right].
$$

例如仅观察到椅腿时，优化 $z$ 拟合观测，再通过 Marching Cubes 提取完整零水平面。

## 4. 为什么不用 Auto-Encoder？

| 维度 | Auto-Encoder | Auto-Decoder |
|---|---|---|
| 隐变量 | 编码器预测 | 梯度优化 |
| 训练 | 编码器与解码器 | 解码器与各样本隐变量 |
| 推理 | 通常一次前向传播 | 迭代优化 |
| 局部观测 | 依赖编码器泛化 | 灵活使用可构造损失的观测 |
| 新增观测 | 依赖具体设计 | 可追加损失项 |

核心优势：形状先验与观测方式解耦，无需专门训练局部观测编码器。代价是推理较慢，可能陷入局部最优。

## 5. 实验与局限

原文表 4：ShapeNet 椅子补全任务中，平均 Chamfer Distance 从 3D-EPN 的 2.83 降至 2.11（约下降 25.4%，沿用原表尺度）。这不是单独针对编码器的消融实验。单视角实验要求观测位于规范坐标系；不可见几何不保证正确。

## 6. 扩展思路

可结合编码器快速初始化 $z_0=E_\phi(X)$，再迭代优化 $z$（非原论文方案）。

**总结：DeepSDF 学习形状先验，并将形状补全转化为隐空间中的逆问题。**

---

来源：[原文第 3–4 节、图 4、公式 4/5/9/10、第 6.3 节及表 4](https://arxiv.org/pdf/1901.05103)。
