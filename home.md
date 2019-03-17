# Crocoddyl: Contact RObot COntrol by Differential DYnamic programming Library

## I. Welcome to crocoddyl

Crocoddyl is an **optimal control library for robot control under contact sequence**. Its solver is based on an efficient Differential Dynamic Programming (DDP) algorithm. Crocoddyl computes optimal trajectories along to optimal feedback gains. It uses Pinocchio for fast computation of robot dynamics and its analytical derivatives.

Crocoddyl is focused on multi-contact optimal control problem (MCOP) which as the form:

$`\mathbf{X}^*,\mathbf{U}^*= \begin{Bmatrix} \mathbf{x}^*_0,\cdots,\mathbf{x}^*_N \\ \mathbf{u}^*_0,\cdots,\mathbf{u}^N \end{Bmatrix} = \arg\min_{\mathbf{X},\mathbf{U}} \sum_{k=1}^N \int_{t_k}^{t_k+\Delta t} l(\mathbf{x},\mathbf{u})dt`$

subject to

$`\mathbf{\dot{x}} = \mathbf{f}(\mathbf{x},\mathbf{u}),`$

$`\mathbf{x}\in\mathcal{X}, \mathbf{u}\in\mathcal{U}, \boldsymbol{\lambda}\in\mathcal{K}.`$

where
 - the state $`\mathbf{x}=(\mathbf{q},\mathbf{v})`$ lies in a manifold, e.g. Lie manifold $`\mathbf{q}\in SE(3)\times \mathbb{R}^{n_j}`$,
 - the system has underactuacted dynamics, i.e. $`\mathbf{u}=(\mathbf{0},\boldsymbol{\tau})`$,
 - $`\mathcal{X}`$, $`\mathcal{U}`$ are the state and control admissible sets, and
 - $`\mathcal{K}`$ represents the contact constraints.

Note that $`\boldsymbol{\lambda}=\mathbf{g}(\mathbf{x},\mathbf{u})`$ denotes the contact force, and is dependent on the state and control.

Let's start by understanding the concept behind crocoddyl design.

# II. Action models

In crocoddyl, an action model combines dynamics and cost models. Each node, in our optimal control problem, is described through an action model. Every time that we want describe a problem, we need to provide ways of computing the dynamics, cost functions and their derivatives. All these is described inside the action model.

To understand the mathematical aspects behind an action model, let's first get a locally linearize version of our optimal control problem as:

$`\mathbf{X}^*(\mathbf{x}_0),\mathbf{U}^*(\mathbf{x}_0) = \arg\max_{\mathbf{X},\mathbf{U}} = cost_T(\delta\mathbf{x}_N) + \sum_{k=1}^N cost_t(\delta\mathbf{x}_k, \delta\mathbf{u}_k)`$

subject to

$`dynamics(\delta\mathbf{x}_{k+1},\delta\mathbf{x}_k,\delta\mathbf{u}_k)=\mathbf{0},`$

where

$`cost_T(\delta\mathbf{x}) = \frac{1}{2} \begin{bmatrix} 1 \\ \delta\mathbf{x} \end{bmatrix}^\top \begin{bmatrix} 0 & \mathbf{l_x}^\top \\ \mathbf{l_x} & \mathbf{l_{xx}} \end{bmatrix} \begin{bmatrix} 1 \\ \delta\mathbf{x} \end{bmatrix}`$

$`cost_t(\delta\mathbf{x},\delta\mathbf{u}) = \frac{1}{2} \begin{bmatrix} 1 \\ \delta\mathbf{x} \\ \delta\mathbf{u} \end{bmatrix}^\top \begin{bmatrix} 0 & \mathbf{l_x}^\top & \mathbf{l_u}^\top\\ \mathbf{l_x} & \mathbf{l_{xx}} & \mathbf{l_{ux}}^\top\\ \mathbf{l_u} & \mathbf{l_{ux}} & \mathbf{l_{uu}} \end{bmatrix} \begin{bmatrix} 1 \\ \delta\mathbf{x} \\ \delta\mathbf{u} \end{bmatrix}`$

$`dynamics(\delta\mathbf{x}_{k+1},\delta\mathbf{x}_k,\delta\mathbf{u}_k) = \delta\mathbf{x}_{k+1} - (\mathbf{f_x}\delta\mathbf{x}_k + \mathbf{f_u}\delta\mathbf{u}_k)`$

where an action model defines a time interval of this problem:

$`actions = dynamics + cost`$

### Important notes:
 - An action model describes the dynamics and cost functions for a node in our optimal control problem.
 - Action models lie in the discrete time space.
 - For debugging and prototyping, we have also implemented NumDiff abstractions. These computations depend only in the defining of the dynamics equation and cost functions. However to asses efficiency, crocoddyl uses **analytical derivatives** computed from Pinocchio.

## II.a Differential and Integrated Action Models

Optimal control solvers require the time-discrete model of cost and dynamics. However, it's often convenient to implement them in continuous time (e.g. to combine with abstract integration rules). In crocoddyl, this continuous-time action models are called "Differential Action Model (DAM)". And together with predefined "Integrated Action Models (IAM)", it possible to retrieve the time-discrete action model.

At the moment, we have:
 - a simpletic Euler and
 - a Runge-Kutte 4 integration rules.

An optimal control problem can be written from a set of DAMs as:

$`\mathbf{X}^*(\mathbf{x}_0),\mathbf{U}^*(\mathbf{x}_0) = \arg\max_{\mathbf{X},\mathbf{U}} = cost_T(\delta\mathbf{x}_N) + \sum_{k=1}^N \int_{t_k}^{t_k+\Delta t} cost_t(\delta\mathbf{x}_k, \delta\mathbf{u}_k) dt`$

subject to

$`dynamics(\delta\mathbf{x}_{k+1},\delta\mathbf{x}_k,\delta\mathbf{u}_k)=\mathbf{0},`$

where

$`cost_T(\delta\mathbf{x}) = \frac{1}{2} \begin{bmatrix} 1 \\ \delta\mathbf{x} \end{bmatrix}^\top \begin{bmatrix} 0 & \mathbf{l_x}^\top \\ \mathbf{l_x} & \mathbf{l_{xx}} \end{bmatrix} \begin{bmatrix} 1 \\ \delta\mathbf{x} \end{bmatrix}`$

$`cost_t(\delta\mathbf{x},\delta\mathbf{u}) = \frac{1}{2} \begin{bmatrix} 1 \\ \delta\mathbf{x} \\ \delta\mathbf{u} \end{bmatrix}^\top \begin{bmatrix} 0 & \mathbf{l_x}^\top & \mathbf{l_u}^\top\\ \mathbf{l_x} & \mathbf{l_{xx}} & \mathbf{l_{ux}}^\top\\ \mathbf{l_u} & \mathbf{l_{ux}} & \mathbf{l_{uu}} \end{bmatrix} \begin{bmatrix} 1 \\ \delta\mathbf{x} \\ \delta\mathbf{u} \end{bmatrix}`$

$`dynamics(\delta\mathbf{\dot{x}},\delta\mathbf{x},\delta\mathbf{u}) = \delta\mathbf{\dot{x}} - (\mathbf{f_x}\delta\mathbf{x} + \mathbf{f_u}\delta\mathbf{u})`$