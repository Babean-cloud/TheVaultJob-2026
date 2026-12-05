# LQR 推导：直道巡线（[`hardcode.ino` 第 455 行](../race_hardcode/hardcode.ino#L455)）

> English summary: for the lateral-error model $`\dot y = v\theta,\ \dot\theta = \omega`$ with $`Q=\mathrm{diag}(q,0)`$, $`R=1`$,
> the Riccati equation has a closed-form solution, so the optimal gain is $`K=[\,\omega_n^2/v,\ \sqrt2\,\omega_n\,]`$:
> exactly a PD law with damping ratio $`1/\sqrt2`$, recomputed every control step from the current speed (gain scheduling).

## 1. 状态空间模型

状态：横向偏移 $`y`$（mm）、车头与胶带夹角 $`\theta`$（rad）；输入：转向角速度 $`\omega`$（rad/s）；$`v`$ 为当前车速。

```math
x=\begin{bmatrix} y\\ \theta \end{bmatrix},\qquad u=\omega,\qquad
\dot x = Ax+Bu,\qquad
A=\begin{bmatrix} 0 & v\\ 0 & 0 \end{bmatrix},\quad
B=\begin{bmatrix} 0\\ 1 \end{bmatrix}
```

即 $`\dot y = v\,\theta`$，$`\dot\theta=\omega`$（小角度近似）。

## 2. 代价函数

```math
J=\int_0^\infty \left( x^{\mathsf T} Q\,x + u^{\mathsf T} R\,u \right) dt,
\qquad
Q=\begin{bmatrix} q & 0\\ 0 & 0 \end{bmatrix},\qquad R = 1
```

只惩罚横向偏移 $`y`$；只有 $`q/R`$ 的比值有意义，所以取 $`R=1`$。

## 3. 代数 Riccati 方程

```math
A^{\mathsf T}P + PA - PBR^{-1}B^{\mathsf T}P + Q = 0,
\qquad
P=\begin{bmatrix} p_{11} & p_{12}\\ p_{12} & p_{22} \end{bmatrix}
```

展开：

```math
PA=\begin{bmatrix} 0 & v\,p_{11}\\ 0 & v\,p_{12} \end{bmatrix},\qquad
A^{\mathsf T}P=\begin{bmatrix} 0 & 0\\ v\,p_{11} & v\,p_{12} \end{bmatrix},\qquad
PBB^{\mathsf T}P=\begin{bmatrix} p_{12}^2 & p_{12}p_{22}\\ p_{12}p_{22} & p_{22}^2 \end{bmatrix}
```

```math
\begin{bmatrix}
q - p_{12}^2 & v\,p_{11}-p_{12}p_{22}\\
v\,p_{11}-p_{12}p_{22} & 2v\,p_{12}-p_{22}^2
\end{bmatrix}
=\begin{bmatrix} 0 & 0\\ 0 & 0 \end{bmatrix}
```

逐项解出（取正定解）：

```math
p_{12}=\sqrt{q},\qquad
p_{22}=\sqrt{2v\sqrt{q}},\qquad
p_{11}=\frac{p_{12}\,p_{22}}{v}
```

## 4. 最优反馈增益 K

```math
K = R^{-1}B^{\mathsf T}P = \begin{bmatrix} 0 & 1 \end{bmatrix} P
=\begin{bmatrix} p_{12} & p_{22} \end{bmatrix}
=\begin{bmatrix} \sqrt{q} & \sqrt{2v\sqrt{q}} \end{bmatrix}
```

```math
u=-Kx \quad\Longrightarrow\quad
\omega = -\sqrt{q}\;y \;-\; \sqrt{2v\sqrt{q}}\;\theta
```

## 5. 闭环极点：用 ωn 选 q

```math
A-BK=\begin{bmatrix} 0 & v\\ -k_1 & -k_2 \end{bmatrix},\qquad
\det\!\big(sI-(A-BK)\big)= s^2 + k_2\,s + v\,k_1 = 0
```

与标准二阶系统 $`s^2+2\zeta\omega_n s+\omega_n^2=0`$ 对照：

```math
\omega_n^2 = v\sqrt{q}\;\;\Longrightarrow\;\; q=\frac{\omega_n^4}{v^2}
```

```math
k_1=\sqrt{q}=\frac{\omega_n^2}{v},\qquad
k_2=\sqrt{2v\sqrt{q}}=\sqrt{2}\,\omega_n,\qquad
2\zeta\omega_n=\sqrt{2}\,\omega_n \;\Longrightarrow\; \zeta=\frac{1}{\sqrt 2}\approx 0.707
```

```math
\boxed{\,K=\begin{bmatrix} \dfrac{\omega_n^2}{v} & \sqrt{2}\,\omega_n \end{bmatrix},\qquad
Q=\begin{bmatrix} \dfrac{\omega_n^4}{v^2} & 0\\ 0 & 0 \end{bmatrix},\qquad R=1\,}
```

代码第 455 行：`wCmd = −(wn*wn/vm)*(yHat − yT) − 1.414f*wn*th;`

## 6. 数值（v = 1000 mm/s，ωn = 7 rad/s，菜单 WN×10 = 70）

```math
Q=\begin{bmatrix} 0.0024 & 0\\ 0 & 0 \end{bmatrix},\qquad R=1,\qquad
K=\begin{bmatrix} 0.049 & 9.9 \end{bmatrix},\qquad
s_{1,2} = -4.95 \pm 4.95\,j
```

| 量 | 公式 | 数值 | 代码 |
|---|---|---|---|
| $`\omega_n`$ | 调参旋钮 | 7 rad/s | 菜单 WN×10 |
| $`q`$ | $`\omega_n^4/v^2`$ | 0.0024 mm⁻² | 隐含 |
| $`k_1`$ | $`\omega_n^2/v`$ | 0.049 (rad/s)/mm | `wn*wn/vm` |
| $`k_2`$ | $`\sqrt2\,\omega_n`$ | 9.9 s⁻¹ | `1.414f*wn` |
| $`\zeta`$ | $`1/\sqrt2`$ | 0.707 | 自动得出 |
| $`v`$ | 当前车速 | 实时 | `vm = max(vCmd,150)` |

## 7. 为什么程序里没有求解过程

- 两状态模型的 Riccati 方程有**解析解**（第 3 节），程序每个控制周期把当前车速 $`v`$ 代入 $`K`$ 的公式即可，不需要数值求解器。
- $`q=\omega_n^4/v^2`$ 随车速变化，$`K`$ 也随车速实时重算（增益调度）。闭环极点因此不随车速变：始终 $`\omega_n=7`$，$`\zeta=0.707`$。
- 直观含义：$`1/\sqrt{q}=v/\omega_n^2\approx 20`$ mm —— 偏 20 mm 和打 1 rad/s 方向“一样贵”。
