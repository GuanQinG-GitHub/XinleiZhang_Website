# World Model Predictive Safety Filtering

Madison Bland, Albert Lin, Joseph Bruno, Somil Bansal, and Jaime Fernández Fisac · [arXiv:2612.06735v1](https://arxiv.org/pdf/2612.06735v1) · 4 December 2026

**If a robot executes the next proposed motion, will it still have a way to avoid failure?** World Model Predictive Safety Filtering (WMPSF) answers this question by simulating the motion followed by several possible recovery maneuvers. A learned world model predicts what happens along each path.

## Why the timing of intervention matters

A robot arm must carry an empty bottle to a bin past two other bottles. Knocking over the empty one is allowed. The arm may even push the full one aside, provided it stays upright. The trial fails if the full bottle falls.

A contact detector would reject some harmless motions. A detector that waits for the bottle to fall would intervene too late. The filter needs to distinguish **a bottle that is still upright** from **a bottle the robot can still keep upright**.

The robot has observations, a history of actions, and a task policy that proposes a short sequence of commands, called an *action chunk*. It lacks direct access to the full physical state and the exact dynamics of contact. Classical model predictive safety filters rely on an accurate simulator. A learned safety critic can score a proposal quickly, but its scalar output makes it difficult to inspect the predicted failure or try a different recovery maneuver.

## How WMPSF makes a decision

**Offline training.** The authors train a world model on recorded observations and actions. An encoder converts images into compact representations called latent states. A dynamics model predicts the next latent state from recent states and actions. A separate evaluator assigns a safety margin $\ell$ to each predicted step. Negative values indicate predicted failure. For the arm, the evaluator learns to recognize a fallen full bottle. A decoder can render predicted frames for inspection after a decision.

**Online filtering.** At each decision, the filter uses a library $B$ of fallback strategies. The arm’s two hand-designed fallbacks move the gripper 10 cm left or right, then hold its pose.

1. **Try the proposed motion.** For each fallback $\beta$, predict what happens if the robot first executes the proposed chunk and then follows $\beta$. Call this plan $p_{a,\beta}$.
2. **Score the weakest point.** A plan receives the lowest safety margin along its predicted trajectory. The proposal receives the highest score among its possible continuations.
3. **Compare immediate recovery.** If the proposal scores below the threshold, evaluate each fallback starting now. Intervene only if the best immediate fallback scores strictly higher. Otherwise keep the proposal, even if every plan scores below threshold.

In simplified notation, [equations 4–6](https://arxiv.org/pdf/2612.06735#page=4) use these scores, where $j$ indexes predicted steps and $p_\beta$ starts the fallback immediately.

$$
J(p)=\min_{1\le j\le |p|}\ell_j^p,\qquad
J_{\mathrm{nom}}=\max_{\beta\in B}J(p_{a,\beta}),\qquad
J_{\mathrm{now}}=\max_{\beta\in B}J(p_\beta).
$$

The experiments use a threshold of zero. After accepting a proposal, the robot executes only that chunk and reassesses. After intervening, it completes the selected fallback before resuming the task.

### Worked example

The scores below are illustrative and have no physical units.

| Plan | Predicted margins over time | Minimum |
|---|---|---:|
| Proposed motion, then left | 3, 1, −2 | −2 |
| Proposed motion, then right | 3, 2, 1 | 1 |

The proposal scores $\max(-2,1)=1$. The filter lets the arm proceed. Moving right remains an option at the next decision.

Suppose the last margin on the right instead drops to −1. The proposal now scores $\max(-2,-1)=-1$. If moving left immediately scores 2, the filter intervenes. **The same leftward move can work now and fail one chunk later.**

## Connection to Hamilton–Jacobi reachability

In a deterministic avoidance problem without disturbances, Hamilton–Jacobi (HJ) reachability asks how large a minimum safety margin a controller can maintain over time. A simplified infinite-horizon objective is

$$
V(x)=\sup_{\pi}\inf_{t\ge0}\ell(x_t^\pi).
$$

Here $x_t^\pi$ is the state reached from $x$ under policy $\pi$. Both formulations seek the best achievable worst moment. HJ optimizes over admissible policies. WMPSF fixes the proposed first chunk and tests a finite set of continuations over a finite horizon. **Failure to find a safe continuation in that set does not establish that failure is inevitable.**

The paper’s long-term safety argument relies on an initially feasible fallback, exact predictions and margins, and a terminal set where a fallback can keep the system safe indefinitely. After an accepted chunk, the remainder of the previously checked plan is still available. This reasoning explains why short predictions can suffice under those assumptions. Model errors break the argument on hardware.

## What the evidence supports

The authors tested 1,000 simulated driving scenarios and 27 physical layouts, once per method per layout. The [closed-loop results in Tables 1 and 3](https://arxiv.org/pdf/2612.06735#page=7) report the following outcomes. Trials can also time out.

| Method | Simulated collisions | Arm failures | Arm successes |
|---|---:|---:|---:|
| Unfiltered task policy | 85.6% | 51.9% | 40.7% |
| Value critic with learned fallback | 41.9% | 55.6% | 44.4% |
| WMPSF-H with hand-designed fallbacks | 36.3% | 25.9% | 66.7% |
| WMPSF-L with an added learned fallback | 37.5% | 44.4% | 48.1% |
| MPSF with true simulator dynamics | 0.0% | — | — |

The most revealing result is that **adding a fallback hurt performance**. Adding an option can only raise or preserve the maximum predicted score. In [Figure 4](https://arxiv.org/pdf/2612.06735#page=9), the full bottle disappears from the model’s imagined recovery. The filter accepts the motion, and the real bottle falls. This example shows how a prediction error can make a risky proposal look recoverable.

### Assessment of novelty

[Model predictive shielding](https://arxiv.org/abs/1905.10691) and [safety checks on learned latent trajectories](https://arxiv.org/abs/2304.11104) predate this paper. Its clearest contribution is combining online comparison of multiple fallbacks with visual predictions that help diagnose decisions on a physical robot.

The results favor WMPSF-H in these tasks. They leave open how much of the gain comes from trajectory prediction itself. The Value baseline uses a different fallback and the same zero threshold despite evidence of poor calibration. It also takes 0.04 seconds per arm decision versus 0.37 seconds for WMPSF-H. A stronger comparison would hold the fallback and world model fixed, calibrate each monitor on held-out data, and compare failure rates at matched intervention rates. That would test the specific advantage over a [learned HJ-style value function](https://arxiv.org/pdf/2502.00935#page=3).
