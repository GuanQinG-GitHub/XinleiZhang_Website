# DeepSDF Reading Notes

> Park et al., *DeepSDF: Learning Continuous Signed Distance Functions for Shape Representation*, CVPR 2019. [Paper](https://arxiv.org/pdf/1901.05103)

## 1. Research Question

How can 3D shapes be represented continuously, and complete geometry recovered from partial observations? Point clouds lack surface topology, meshes have irregular topology, and the storage of dense voxel grids grows with the cube of the resolution.

## 2. Core Method: A Continuous Implicit Representation

A signed distance function (SDF) is negative inside, positive outside, and zero on the surface. A shared decoder (an MLP) takes a shape latent code $z_i$ and a query point $x$ and outputs the distance:

$$
f_\theta(z_i,x)\approx \mathrm{SDF}_i(x),\qquad
\mathcal S_i=\{x\in\mathbb R^3:f_\theta(z_i,x)=0\}.
$$

## 3. Auto-Decoder: Training and Inference

**Training (Eq. 9)**: initialize a latent code for each object, and jointly learn the network parameters $\theta$ and the latent codes $z_i$.

$$
\min_{\theta,\{z_i\}}\sum_i\left[\sum_j\mathcal L(f_\theta(z_i,x_{ij}),s_{ij})+\frac{\|z_i\|_2^2}{\sigma^2}\right].
$$

Here $s_{ij}$ is the ground-truth SDF; the clamped L1 loss (Eq. 4) focuses on the region near the surface; a Gaussian prior regularizes the latent codes.

$$
\mathcal L(a,b)=|\operatorname{clip}(a,-\delta,\delta)-\operatorname{clip}(b,-\delta,\delta)|.
$$

**Inference (Eq. 10)**: fix $\theta^*$ and use the observed samples $X$ to compute a maximum a posteriori (MAP) estimate.

$$
z^*=\arg\min_z\left[\sum_{(x,s)\in X}\mathcal L(f_{\theta^*}(z,x),s)+\frac{\|z\|_2^2}{\sigma^2}\right].
$$

For example, when only the legs of a chair are observed, optimize $z$ to fit the observations, then extract the complete zero level set with Marching Cubes.

## 4. Why Not an Auto-Encoder?

| Aspect | Auto-Encoder | Auto-Decoder |
|---|---|---|
| Latent code | Predicted by the encoder | Optimized by gradient descent |
| Training | Encoder and decoder | Decoder and per-sample latent codes |
| Inference | Usually a single forward pass | Iterative optimization |
| Partial observations | Rely on the encoder generalizing | Any observation that defines a loss can be used |
| New observations | Depends on the specific design | Add a loss term |

Key advantage: the shape prior is decoupled from how the shape is observed, so no dedicated encoder for partial observations has to be trained. The cost is slower inference and possible local optima.

## 5. Experiments and Limitations

Table 4 of the paper: on ShapeNet chair completion, the mean Chamfer distance drops from 2.83 for 3D-EPN to 2.11 (about a 25.4% reduction, on the table's original scale). This is not an ablation isolating the encoder. The single-view experiments require the observations to be in a canonical coordinate frame; unseen geometry is not guaranteed to be correct.

## 6. Possible Extension

An encoder could provide a fast initialization $z_0=E_\phi(X)$, followed by iterative optimization of $z$ (not part of the original paper).

**Summary: DeepSDF learns a shape prior and turns shape completion into an inverse problem in latent space.**

---

Source: [Sections 3–4, Fig. 4, Eqs. 4/5/9/10, Section 6.3 and Table 4 of the paper](https://arxiv.org/pdf/1901.05103).
