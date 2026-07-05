# Piecewise Sparse Network Control

This repository contains a compressed-sensing-based implementation for sparse control of a network dynamical system.

The project studies how to drive a network to desired final states using sparse control inputs. The main idea is to formulate the control problem as an underdetermined inverse problem and solve it using sparse recovery methods.

The implemented methods include:

- Orthogonal Matching Pursuit
- Piecewise Orthogonal Matching Pursuit
- Piecewise Sparse Bayesian Learning

The main comparison is between standard sparse recovery and piecewise-structured sparse recovery. Standard OMP enforces only a global sparsity budget, while the piecewise methods enforce sparsity separately at each time block.

## Project Overview

Consider a discrete-time linear network system

$$
x_{t+1} = A x_t + u_t,
$$

where:

- $x_t \in \mathbb{R}^{N}$ is the network state at time $t$,
- $A \in \mathbb{R}^{N \times N}$ is the network dynamics matrix,
- $u_t \in \mathbb{R}^{N}$ is the control input at time $t$.

The goal is to find a sequence of sparse control inputs

$$
u = [u_0, u_1, \ldots, u_{T-1}]
$$

that drives the system to a desired final state.

Assuming $x_0 = 0$, the final state can be written as

$$
x_T =
A^{T-1}u_0 +
A^{T-2}u_1 +
\cdots +
Au_{T-2}
+
u_{T-1}.
$$

This can be written compactly as

$$
x_T = C u,
$$

where $C$ is the controllability matrix

$$
C =
\begin{bmatrix}
A^{T-1} & A^{T-2} & \cdots & I
\end{bmatrix}.
$$

In this project, the number of unknown control variables is much larger than the state dimension. Therefore, the system

$$
C u = x_T
$$

is underdetermined.

Compressed sensing is used to recover a sparse control vector $u$ that still achieves the desired final state.

## Compressed Sensing Interpretation

The compressed sensing form is

$$
y = \Phi z,
$$

where:

- $y$ is the desired final state,
- $\Phi$ is the normalized controllability matrix,
- $z$ is a sparse normalized control vector.

The original control vector is recovered by undoing the column normalization.

The sparse recovery problem is

$$
\min_u \|u\|_0
\quad
\text{subject to}
\quad
Cu = x_T.
$$

Since direct $\ell_0$ minimization is combinatorial, greedy and Bayesian sparse recovery methods are used instead.

The key structure in this project is **piecewise sparsity**. The control vector is divided into time blocks:

$$
u =
[u_0, u_1, \ldots, u_{T-1}],
$$

and each block is constrained to have at most $s$ active nodes:

$$
\|u_t\|_0 \leq s
\quad
\text{for each time block } t.
$$

This is different from ordinary sparse recovery, which only controls the total number of active coefficients across all time blocks.

## Dataset and Problem Setup

The dataset contains:

- a network dynamics matrix $A$,
- 1000 desired final states.

The experiment uses:

| Quantity | Value |
|---|---:|
| Number of nodes | $N = 25$ |
| Time horizon | $T = 25$ |
| Number of control variables | $N \times T = 625$ |
| Number of target final states | 1000 |
| State dimension | 25 |

The controllability matrix has size

$$
C \in \mathbb{R}^{25 \times 625}.
$$

This means the problem is highly underdetermined, because only 25 final-state equations are used to recover 625 possible control variables.

## Repository Structure

```text
piecewise-sparse-network-control/
│
├── README.md
├── requirements.txt
│
├── notebooks/
│   └── network_opinion_control.ipynb
│
├── src/
│   └── utils.py
│
├── data/
│   └── piecewise_sparse_network.mat
│
└── figures/
    ├── omp_support_frequency_s2.png
    └── pomp_support_frequency_s2.png
```

## Implemented Files

| File | Description |
|---|---|
| `notebooks/network_opinion_control.ipynb` | Main notebook for data exploration, controllability analysis, sparse recovery experiments, and result visualization. |
| `src/utils.py` | Utility functions for building the controllability matrix, matrix diagnostics, OMP, POMP, Piecewise SBL, evaluation, and support-frequency analysis. |
| `data/piecewise_sparse_network.mat` | Dataset containing the network matrix and target final states. |
| `figures/omp_support_frequency_s2.png` | Support-frequency heatmap for standard OMP with $s = 2$. |
| `figures/pomp_support_frequency_s2.png` | Support-frequency heatmap for Piecewise OMP with $s = 2$. |

## Implemented Methods

### 1. Orthogonal Matching Pursuit

Orthogonal Matching Pursuit is used as a baseline sparse recovery method.

For a target final state $y$, OMP solves an approximate sparse recovery problem using the normalized controllability matrix. It repeatedly:

1. computes correlations between the residual and all columns,
2. selects the column with the largest absolute correlation,
3. solves a least-squares problem over the selected support,
4. updates the residual.

In this project, OMP uses a global sparsity budget

$$
K = T s.
$$

This gives OMP the same total sparsity budget as the piecewise method, but it does not enforce where the active controls appear in time.

### 2. Piecewise Orthogonal Matching Pursuit

Piecewise OMP modifies ordinary OMP by enforcing a time-block sparsity constraint:

$$
\|u_t\|_0 \leq s
\quad
\text{for every } t.
$$

Instead of allowing the algorithm to place all active controls in a few time blocks, POMP keeps at most $s$ active nodes per time block.

This makes the recovered control more structured and better aligned with the original piecewise-sparse control assumption.

### 3. Piecewise Sparse Bayesian Learning

Piecewise Sparse Bayesian Learning estimates one variance parameter for each coefficient. Large learned variances indicate coefficients that are likely to be active.

After learning the coefficient variances, the method keeps the largest entries in each time block, again enforcing

$$
\|u_t\|_0 \leq s.
$$

This gives a probabilistic sparse recovery alternative to greedy pursuit.

## Numerical Results

### Matrix Diagnostics

The notebook first builds the controllability matrix and checks its numerical conditioning.

Important observations:

| Quantity | Value |
|---|---:|
| Shape of $A$ | $25 \times 25$ |
| Shape of target states | $1000 \times 25$ |
| Shape of controllability matrix $C$ | $25 \times 625$ |
| Raw condition number of $C$ | about $7.22 \times 10^{16}$ |
| Condition number after column normalization | about 16.67 |

Column normalization is important because the raw controllability matrix is extremely ill-conditioned. After normalization, sparse recovery becomes much more numerically stable.

A least-squares sanity check also shows that using the normalized matrix gives near-zero reconstruction error, while the raw matrix gives much larger numerical error.

## Sparse Recovery Results

The methods were evaluated over 1000 target final states.

### OMP Results

| $s$ | Global budget $K = Ts$ | Mean error | Mean control energy |
|---:|---:|---:|---:|
| 1 | 25 | $1.43 \times 10^{-15}$ | 4.36 |
| 2 | 50 | $1.94 \times 10^{-15}$ | 3.62 |
| 3 | 75 | $2.02 \times 10^{-15}$ | 3.27 |
| 4 | 100 | $2.12 \times 10^{-15}$ | 3.07 |
| 5 | 125 | $2.09 \times 10^{-15}$ | 2.95 |

OMP achieves almost exact final-state reconstruction. However, the support distribution is not piecewise balanced. It tends to concentrate many selected controls in specific time blocks.

### Piecewise OMP Results

| $s$ | Mean error | Mean control energy | Largest observed block sparsity |
|---:|---:|---:|---:|
| 1 | $1.52 \times 10^{-8}$ | 57.04 | 1 |
| 2 | $1.04 \times 10^{-13}$ | 10.19 | 2 |
| 3 | $9.17 \times 10^{-15}$ | 7.96 | 3 |
| 4 | $4.16 \times 10^{-15}$ | 6.58 | 4 |
| 5 | $3.34 \times 10^{-15}$ | 5.77 | 5 |

POMP also achieves very small reconstruction error, while strictly respecting the piecewise sparsity constraint.

For example, when $s=2$, no time block uses more than 2 active control nodes.

### Piecewise Sparse Bayesian Learning Results

| $s$ | Mean error | Mean control energy | Largest observed block sparsity |
|---:|---:|---:|---:|
| 1 | $1.61 \times 10^{-8}$ | 77.30 | 1 |
| 2 | $1.24 \times 10^{-13}$ | 7.91 | 2 |
| 3 | $7.16 \times 10^{-15}$ | 5.53 | 3 |
| 4 | $3.73 \times 10^{-15}$ | 4.55 | 4 |
| 5 | $3.37 \times 10^{-15}$ | 4.12 | 5 |

Piecewise SBL gives similarly accurate reconstruction and often uses lower control energy than POMP for larger values of $s$.

## Result Figures

### OMP Support Frequency

<p align="center">
  <img src="figures/omp_support_frequency_s2.png" width="850"/>
</p>

**Figure 1.** Support frequency heatmap for standard OMP with $s=2$ and global sparsity budget $K=50$. OMP is allowed to use the total sparsity budget anywhere in the control horizon. The heatmap shows that OMP strongly concentrates selections in later time blocks, especially near the final time block.

### Piecewise OMP Support Frequency

<p align="center">
  <img src="figures/pomp_support_frequency_s2.png" width="850"/>
</p>

**Figure 2.** Support frequency heatmap for Piecewise OMP with $s=2$. Unlike ordinary OMP, POMP enforces at most two active nodes per time block. The support is therefore more distributed across time and follows the piecewise-sparse control structure.

## Interpretation of the Results

The main result is that both OMP and POMP can reconstruct the desired final states with very small error, but they produce different control structures.

OMP is accurate, but it uses a global sparsity budget. Because it is not constrained per time block, it can place many active controls in a few time blocks. This gives low reconstruction error, but it does not respect the desired piecewise sparsity pattern.

POMP is also accurate, but it enforces a more structured solution. It limits each time block to at most $s$ active control nodes, which makes it more appropriate for a control setting where only a small number of nodes can be controlled at each time.

The support-frequency heatmaps make this difference visible. OMP concentrates support near the later time blocks, while POMP spreads support over a larger portion of the horizon and respects the per-block sparsity constraint.

Piecewise SBL provides another structured sparse recovery method. It learns coefficient relevance through Bayesian variance parameters and then enforces the same per-block sparsity rule. Its reconstruction errors are also very small, and it often gives lower control energy than POMP.

## Why This Is Related to Compressed Sensing

This project is closely related to compressed sensing because the control problem is rewritten as a sparse inverse problem.

The controllability equation

$$
x_T = C u
$$

has many more unknowns than equations. Without additional structure, there are infinitely many control inputs that can reach the same final state.

Compressed sensing resolves this ambiguity by looking for sparse solutions. In this project, sparsity means that only a small number of nodes are controlled at each time block.

The compressed sensing viewpoint provides:

- an underdetermined linear system,
- a sparse unknown vector,
- greedy sparse recovery algorithms,
- column normalization and coherence diagnostics,
- support recovery analysis,
- structured sparsity through time blocks.

The key extension beyond standard compressed sensing is the piecewise constraint

$$
\|u_t\|_0 \leq s.
$$

This constraint makes the solution more meaningful for network control, because it limits the number of controlled nodes at every time step rather than only limiting the total number of active controls.

## How to Run

Install the required Python packages:

```bash
pip install numpy scipy matplotlib
```

Open the notebook:

```bash
jupyter notebook notebooks/network_opinion_control.ipynb
```

Then run the cells in order.

## Key Takeaways

<div align="center">

<table>
  <tr>
    <th>Concept</th>
    <th>Main Takeaway</th>
  </tr>
  <tr>
    <td><b>Network control</b></td>
    <td>The final-state control problem can be written as an underdetermined linear system.</td>
  </tr>
  <tr>
    <td><b>Compressed sensing</b></td>
    <td>Sparse recovery methods can select a small number of control actions that reproduce the target final state.</td>
  </tr>
  <tr>
    <td><b>OMP baseline</b></td>
    <td>OMP achieves nearly exact reconstruction but does not enforce sparsity inside each time block.</td>
  </tr>
  <tr>
    <td><b>Piecewise OMP</b></td>
    <td>POMP enforces at most $s$ active nodes per time block while still achieving very small reconstruction error.</td>
  </tr>
  <tr>
    <td><b>Piecewise SBL</b></td>
    <td>Piecewise Sparse Bayesian Learning gives a probabilistic sparse recovery alternative and can reduce control energy.</td>
  </tr>
  <tr>
    <td><b>Support heatmaps</b></td>
    <td>The heatmaps show that OMP concentrates support in later time blocks, while POMP produces a more structured piecewise-sparse support.</td>
  </tr>
</table>

</div>

## License

MIT