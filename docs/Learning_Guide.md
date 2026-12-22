# From linkage geometry to balance control

## 1. Geometry answers where, not whether it can lift

Use metres, seconds, kilograms and radians internally. A is the hip, B the upper tie-rod pivot, D the knee, C the rear extension pin and E the wheel axle. The loop is A-D-C-B-A; C-D-E is one rigid member. With A=(0,0), positive vertical upward, and hip angle q measured from downward vertical toward the rear, D=AD[-sin(q),-cos(q)]. Find C by intersecting a circle of radius CD about D and radius BC about B. Two intersections mean two assembly branches; retain the branch matching CAD. Then E=D+(DE/CD)(D-C).

The distance checks in `validate_linkage` are independent of the circle-intersection construction. Differentiating the two circle constraints gives dC/dq and thus dE/dq. This Jacobian translates hip speed into wheel-relative speed, and endpoint force into generalized torque through virtual work. Near a singular configuration the derivative can become large; a good-looking trajectory alone is insufficient.

Height = wheel radius - E_vertical + chassis-top offset, for an upright chassis on level ground. Horizontal wheel offset Ex measures departure from a plumb line through the hip. Stroke is maximum minus minimum height over the tested range. Transmission angle describes the angle between the coupler and follower; it helps flag poor mechanical advantage, but is not a load rating. These results validate candidate dimensions, not an 'ideal' or globally optimal design.

## 2. A moving robot cannot remain fixed to the world

A fixed chassis is useful for the linkage test. Balancing requires body pitch and axle translation to move. Moving the CAD origin to the COM is valid and does not change the physics. The model still needs each body's mass, COM and inertia relative to the joints. Hollowing a gear assembly simplifies contact geometry, but its replacement mass and inertia must represent the real actuator. The exported overrides are retained as design assumptions.

## 3. Why wheels catch a falling body

Define state z=[x, xdot, theta, thetadot], with theta the forward tilt of the non-wheel COM from vertical. Let m be non-wheel mass, l the axle-to-COM distance, J the body's pitch inertia about its COM, r wheel radius, and tau the sum of wheel output torques. Equivalent translation inertia Me includes total mass and wheel rotational inertia divided by r squared.

The fixed-height equations implemented are:

```text
[Me             m*l*cos(theta)] [xddot    ]
[m*l*cos(theta)  J + m*l^2     ] [thetaddot]
 = [tau/r - b*xdot + m*l*sin(theta)*thetadot^2 + Fpush]
   [-tau - bp*thetadot + m*g*l*sin(theta)]
```

The -tau term is the reaction torque acting on the body. Ignoring it changes the dynamics. Gravity destabilizes the upright equilibrium; wheel motion moves the support under the COM. This model assumes pure rolling and cannot predict slipping, tire deformation or impact.

## 4. What LQR actually optimizes

Linearize near upright: zdot=A*z+B*tau. Sample at Ts to obtain z[k+1]=Ad*z[k]+Bd*tau[k]. LQR minimizes the infinite-horizon sum of z'Qz+tau'Rtau for that linear model. Larger tilt weight penalizes tilt more; larger R penalizes effort more. The returned gain K gives tau=-K(z-z_reference). Signs depend on coordinate conventions: a negative K is not inherently an error.

This project checks controllability and that the discrete closed-loop poles lie inside the unit circle. It then tests the gain on the nonlinear model with torque saturation. These are necessary checks, not a proof of stability for all states. LQR is not universally better than PID; it coordinates several states using a model, whereas PID may be simpler and robust enough for a given task. A fair comparison needs both controllers tuned against the same scenarios and constraints; that comparison is not claimed here.

The controller initially assumes perfect state measurements. Real hardware requires wheel encoders, an IMU, filtering/estimation and latency handling. Encoder position alone cannot measure body tilt. The provided DC wheel-motor label already mentions an encoder; its motor-shaft versus output-shaft resolution must be checked.

## 5. Extending to height changes

The hip schedule prescribes slow, smooth symmetric motion. Each component's COM and orientation is transformed with the linkage. The generalized coordinates are [x, chassis pitch, hip angle]. Summing translational and rotational kinetic energies gives M(q), and gravity gives G(q). Numerical derivatives of M supply the velocity terms. The free x/pitch equations are integrated while hip motion is prescribed; the remaining equation estimates required hip torque. Gain scheduling adjusts LQR for changing COM height and pitch inertia.

This is a useful feasibility study, not a closed-loop hip servo simulation. The very small tilt result follows from symmetry, slow motion, ideal state feedback and the prescribed actuator assumption. It must not be presented as expected hardware precision.

## 6. Read the results critically

The open-loop run stops at 45 degrees; that is a model threshold, not simulated ground impact. The 0.145 s recovery metric refers only to remaining within 1 degree of tilt, not complete state settling. The Simscape/MATLAB comparison checks independent implementations of the same assumptions; it does not validate those assumptions against reality. The 3.205 N m hip demand is a design requirement. A 750 Kv rating and 19:1 ratio alone do not establish available torque without current, efficiency and thermal limits.

## Sources

- MathWorks, LQR: https://www.mathworks.com/help/control/ref/lti.lqr.html
- MathWorks, discrete LQR: https://www.mathworks.com/help/control/ref/lti.dlqr.html
- MathWorks, CAD import: https://www.mathworks.com/help/sm/ug/import-robot-arm-model.html
- MathWorks, custom inertia: https://www.mathworks.com/help/sm/ug/specify-custom-inertia.html
- Project-specific geometry, masses and numerical results: supplied CAD export and the reproducible files in this repository.
