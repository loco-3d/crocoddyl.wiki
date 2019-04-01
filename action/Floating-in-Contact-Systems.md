# Differential Action Model for Floating in Contact Systems (DAMFIC)

## I. Introduction

As you might know, a differential action model describes the systems dynamics and cost function in continuous-time. For multi-contact locomotion, the robot dynamics can be modeled as:

$`\left[\begin{matrix}\mathbf{M} & \mathbf{J}^{\top}_c \\{\mathbf{J}_{c}} & \mathbf{0}\end{matrix}\right]
  \left[\begin{matrix} \dot{\mathbf{v}} \\ -\boldsymbol{\lambda} \end{matrix}\right]
  = \left[\begin{matrix} \boldsymbol{\tau}_b \\ -\dot{\mathbf{J}}_c \mathbf{v}\end{matrix}\right]`$

where $`\mathbf{M}`$ is formally the metric tensor over the configuration manifold $`\mathbf{q}`$, $`\begin{bmatrix} \mathbf{J}_{c_1} & \cdots & \mathbf{J}_{c_f}\end{bmatrix}\in\mathbb{R}^{kp\times n}`$ is a stack of $`f`$ contact Jacobians. This equation of motions imposes holonomic constraints (equality constraints) in the predefined contact placements. Note that the holonomic constraint has the form:

$`\mathbf{J}_{c} \dot{\mathbf{v}} + \mathbf{J}^{\top}_c \mathbf{v} = \mathbf{0}`$.

On the other hand, the `DifferentialActionModelFloatingInContact` class uses a cost manager class (called `CostModelSum` which handles a set of defined cost functions. In Crocoddyl, there is a set of predefined cost functions such as:
 - CoM tracking (`CostModelCoM`).
 - Frame placement and position tracking (`CostModelFramePlacement` and `CostModelFrameTranslation`).
 - Frame velocity (or linear velocity) tracking (`CostModelFrameVelocity` or `CostModelFrameVelocityLinear`).
 - State and control regularization and tracking (`CostModelState` and `CostModelControl`).
 - Force tracking (`CostModelForce`), among others.

*Note*: all these cost models use an activation function. With this, we can impose different cost function such as weighted quadratic ones. A cost model describes a residual vector, instead an activation model describe a function based on a residual.

## Formulating a DAMFIC 
For creating an object of DAM for floating in contact systems you just need to pass:
 1. The Pinocchio model that describes your robot.
 2. The actuation model that describes your robot. For simple floating-system you might use `ActuationModelFreeFloating`.
 3. The contact model of this action instant. We'll later describe how to describe a set of contact
 4. The cost model of this action instant. You might include one of the above describe cost functions.

```python
damfic = DifferentialActionModelFloatingInContact(pinocchioModel,
                                                  actuationModel,
                                                  contactModel,
                                                  costModel)
```