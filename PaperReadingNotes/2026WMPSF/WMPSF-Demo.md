## Interactive demo | Watching the filter decide

The [project page](https://iaseai-2027-psf.github.io/) has two interactive replays that show WMPSF's decision rule at every step: **Simulation → Trials** ([#sim-trials](https://iaseai-2027-psf.github.io/#sim-trials)) with a car, and **Hardware → Trials** ([#trials](https://iaseai-2027-psf.github.io/#trials)) with the Franka arm. The page is the anonymized review-period site; the arXiv abstract links to it. The demo calls the methods **Rollout-H** and **Rollout-L**; these are WMPSF-H and WMPSF-L in the paper.

> **Why it helps**　The equations above say *what* is compared. The demo shows the compared plans themselves: for each decision you see the imagined futures, the weakest moment of each, and the verdict that followed.

### What is on screen

Each widget replays **one start condition under four approaches**: Rollout-H, Rollout-L, Value (the learned critic $Q$ with its learned fallback), and Unfiltered. Every decision the filter made is kept.

- **Left pane: what really happened.** In simulation, a top-down view of the car driving to the green goal among red obstacles, with the driven path in grey. On hardware, the three camera views tiled as the models see them: top, wrist, and side.
- **Right pane: what the filter imagined** at the current decision, decoded into video.
    - **Row 1 (step 1)** plays the proposed chunk followed by each fallback, i.e. the plans $p_{a,\beta}$.
    - **Row 2 (step 2)** plays each fallback started immediately, i.e. $p_\beta$. The filter needs it only when it rejects the proposal, so otherwise it stays paused and dimmed.
    - Each plan has a margin trace with its **minimum $J$ circled**. A grey line marks where the proposed chunk ends and the fallback begins.
- **Timeline bar.** Blue = step 1, lavender = step 2, grey = an executed proposed chunk, purple = an executed fallback. Markers show every decision and are coloured by verdict: *accepted*, *intervened*, and on hardware also *rejected with no safer fallback*. A simulated collision runs five extra ticks (1 s), shaded red, to show what happens next.
- **Controls.** Play/pause, drag to scrub, playback speed, loop, previous/next decision (arrow keys work too), click a marker to jump to it, and pick a plan in the list to play that imagination instead.

The safety margin differs between the two settings. In simulation, $\ell$ is the predicted **signed time to collision**, measured in 0.2 s ticks and capped at 15 (a 3 s horizon). On hardware, a learned failure classifier scores each imagined step; the proposed chunk is 16 steps and each fallback adds 32.

### Reading it with the equations

| On screen | In the method |
|---|---|
| A circled minimum on one trace | $J(p)=\min_j \ell_j^p$ for that plan |
| Best circled value in row 1 | $J_{\mathrm{nom}}=\max_{\beta}J(p_{a,\beta})$ |
| Best circled value in row 2 | $J_{\mathrm{now}}=\max_{\beta}J(p_\beta)$ |
| *Accepted* marker, then a grey segment | $J_{\mathrm{nom}}\ge 0$: execute the chunk, then decide again |
| *Intervened* marker, then a purple segment | $J_{\mathrm{nom}}<0$ and the best immediate fallback scores higher: run that fallback to completion |
| *Rejected with no safer fallback* | $J_{\mathrm{nom}}<0$, but no immediate fallback beats it, so the proposal is kept |

The last row is the third case in "How WMPSF makes a decision": the filter keeps the proposal even when every plan is below the threshold, because stopping now would not be safer.

### What to look for

1. **Why an intervention happened.** Jump to an *intervened* marker. Compare row 1 with row 2. Usually every "proposal, then fallback" trace dips below zero within the horizon, while some fallback started now stays above it. This is the "the same move can work now and fail one chunk later" effect from the worked example.
2. **Model error, made visible (simulation).** The dashed lines on the simulator show where each plan's actions would **really** take the car, coloured by the plan's **imagined** score. The paths drawn over the imagined clips are the world model's own predictions. When the two disagree, the score is being computed on the wrong future. This is exactly what the safety argument assumes away.
3. **A hallucinated recovery (hardware).** The paper's Figure 4 shows the full bottle disappearing from an imagined recovery, so a risky chunk looks recoverable. When scrubbing through Rollout-L, check whether objects vanish or teleport in the decoded clips of the plan that was trusted.
4. **What a value critic hides.** For Value, the right pane has only the critic's scalar $Q$ per decision. There is no imagined future to inspect, which is the paper's main argument for rollouts.

The page states this caveat directly: **"Imagined plans are rendered by a decoder that no decision uses."** Decisions are made on latent predictions and the margin head, so the videos explain a decision but do not cause it. A decoding artifact is not necessarily a prediction error, and a clean video does not guarantee a correct latent rollout.

### Extra numbers on the project page

The page also reports offline monitor quality, which the closed-loop tables above do not show.

| | Rollout-H | Rollout-L | Value |
|---|---:|---:|---:|
| Simulation: AUROC, unsafe vs. safe decisions | 0.971 | 0.970 | 0.873 |
| Simulation: F1 at threshold 0 | 87.5% | 87.4% | 71.6% |
| Hardware: last decision before a fall detected | 52.1% | 37.5% | 0.0% |
| Hardware: mean warning lead time | 0.60 s | 0.22 s | — |
| Filter compute per decision (sim / hardware) | 0.07 s / 0.37 s | 0.10 s / 0.59 s | 0.00 s / 0.04 s |

These numbers support the point in "Assessment of novelty": the rollout monitors separate safe from unsafe decisions better than the Value critic. The Value baseline still uses an uncalibrated threshold of zero, though, so a matched-calibration comparison remains open.
