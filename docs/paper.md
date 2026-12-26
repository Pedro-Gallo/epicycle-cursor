# A chain of circles that follows the mouse

**Abstract.** A planar chain of $N$ circles with fixed radii has its tip driven to a moving target, the mouse. The angles are the only unknowns. At each instant the angular velocities are the ones closest to a prescribed "natural" motion among all those that give the tip the desired velocity. The natural motion fades out as the mouse slows down, so the circles turn with the mouse and rest with it. This note derives that law, proves its main properties, including that the circles always come to rest when the mouse does, and describes the discrete algorithm in `js/solver.js`. An appendix treats the variant in which the circles keep turning.

**Convention.** Definitions, propositions and proofs are mathematics. Anything measured from the running solver is labelled **Observed** and refers to the setup in Section 13.

## Introduction

Fourier epicycles are a well-known animation: a chain of circles, each centered on the edge of the previous one, turns at constant speeds, and the tip of the chain draws a picture. The radii and speeds come from the Fourier coefficients of that picture, so everything is computed before the motion starts.

Here there is no picture. The only input is the mouse, and nobody knows where it will go next. We want to keep the look of the epicycles, circles of fixed size turning at different speeds, while the tip follows the mouse. When the mouse stops, the circles should come to rest too. The radii are not allowed to change: this is an aesthetic requirement, and it shapes everything below.

Three simpler ideas do not meet these goals:

- **Turn every circle at a constant speed.** The path is then decided in advance and cannot react to the mouse (Proposition 1).
- **Recompute a Fourier transform of the latest mouse samples.** The radii are the sizes of the Fourier coefficients, so they change at every frame.
- **Carry the whole machine along with the mouse.** The radii stay fixed, but the chain only orbits the cursor and its tip does not follow it.

What remains is to fix the radii and let the *angles* react. The problem then looks like one from robotics: a chain of rigid links joined by rotating joints is a robot arm, and choosing the joint motion that moves the hand as required is called *inverse kinematics*. Our arm has many more joints than it needs to reach a point of the plane. Roboticists call such an arm *redundant*, and this surplus is what we use to make the circles turn like epicycles while the hand does its job.

The paper borrows one idea from each of several fields, each to answer a specific question:

| Question | Idea | Field | Section |
|---|---|---|---|
| Where can the tip go? | reachable set of a linkage | geometry | 3 |
| How do the circles move the tip? | Jacobian | robotics | 4 |
| What velocity should the tip have? | filtering, feedforward and feedback | control theory | 5 |
| When should the circles turn? | a gain that depends on the mouse speed | control theory | 5 |
| Which of the many possible motions do we choose? | constrained least squares | optimization | 6 |
| How can the circles turn without disturbing the tip? | null-space motion | linear algebra, robotics | 7 |
| What if the arm gets stuck in a straight line? | damped least squares | numerical analysis, robotics | 8 |
| Do the circles really come to rest? | energy-like (Lyapunov) functions | dynamical systems | 9 |
| How does a computer run this? | time discretization | numerical analysis | 10 |

The project has two pages. `still.html` is the version described here. In `index.html` the circles keep turning when the mouse stops. The two differ in a single factor, and Appendix A studies the second one.

None of these ideas is new by itself. Section 14 lists where they come from and what is closest to this project.

## 1. Notation

This table is for reference. Each symbol is also introduced in the text before it is first used.

Points of the plane are written as vectors in $\mathbb{R}^2$ or as complex numbers, with $(x,y)$ identified with $x+iy$. Lengths are CSS pixels (px), with the origin at the window center. The canvas $y$ axis points down, so increasing angles turn clockwise on screen; no formula depends on this.

| Symbol | Name | Space | Units |
|---|---|---|---|
| $N$ | number of circles | integers, slider $5$ to $60$ | none |
| $k$ | circle index | $1,\dots,N$ | none |
| $r=(r_k)$ | radii, constant during motion | $(0,\infty)^N$ | px |
| $R=\sum_k r_k$ | total length | $(0,\infty)$ | px |
| $r_{\max}=\max_k r_k$ | largest radius | $(0,\infty)$ | px |
| $C$ | distance from window center to a corner | $(0,\infty)$ | px |
| $q$ | size of the last circle relative to the first | $[0.05,1]$ | none |
| $\theta=(\theta_k)$ | angles | $\mathbb{R}^N$ | rad |
| $\theta'$ | angular velocities | $\mathbb{R}^N$ | rad/s |
| $\omega_0$ | base natural speed | $[0,2]$ | rad/s |
| $\omega=(\omega_k)$ | natural speeds | $\mathbb{R}^N$ | rad/s |
| $V_{1/2}$ | half-activity speed, $200$ | $(0,\infty)$ | px/s |
| $\zeta$ | activity | $[0,1)$ | none |
| $\hat\omega=\zeta\omega$ | wanted speeds | $\mathbb{R}^N$ | rad/s |
| $z$ | tip | $\mathbb{R}^2$ | px |
| $m$ | mouse | $\mathbb{R}^2$ | px |
| $\bar m$ | clamped mouse | $\mathbb{R}^2$ | px |
| $s$ | smoothed mouse | $\mathbb{R}^2$ | px |
| $s'$ | velocity of the smoothed mouse | $\mathbb{R}^2$ | px/s |
| $e=s-z$ | tip error | $\mathbb{R}^2$ | px |
| $v$ | desired tip velocity | $\mathbb{R}^2$ | px/s |
| $\kappa$ | smoothing rate | $[2,40]$ | 1/s |
| $\lambda$ | eagerness | $[1,30]$ | 1/s |
| $u_k$ | column $k$ of $J$ | $\mathbb{R}^2$ | px |
| $J$ | Jacobian | $\mathbb{R}^{2\times N}$ | px |
| $M=JJ^T$ | Gram matrix | $\mathbb{R}^{2\times 2}$ | px² |
| $\eta$ | Lagrange multiplier | $\mathbb{R}^2$ | 1/(px s) |
| $\mu$ | smallest eigenvalue of $M$ | $[0,\infty)$ | px² |
| $\tau$ | damping threshold | $(0,\infty)$ | px² |
| $d$ | damping | $[0,\tau]$ | px² |
| $J^+$ | pseudoinverse of $J$ | $\mathbb{R}^{N\times 2}$ | 1/px |
| $P$ | projector onto $\ker J$ | $\mathbb{R}^{N\times N}$ | none |
| $h$ | time step, $1/240$ | $(0,\infty)$ | s |

$|\cdot|$ is the Euclidean norm, and $I$ is the identity matrix of the size required by context. Radians count as dimensionless.

## 2. Problem

We first describe the chain. There are $N$ circles, numbered $k=1,\dots,N$, and circle $k$ has a fixed radius $r_k>0$. The first circle is centered at the origin, which is the center of the window. On each circle we mark one point, and the next circle is centered at that point. The segment from the center of circle $k$ to its marked point is called *link* $k$.

The only thing that can change is the direction of each link. Let $\theta_k$ be the angle of link $k$, measured from the fixed horizontal axis and not from the previous link. As a complex number, link $k$ is then $r_ke^{i\theta_k}$. We collect the angles in one vector $\theta=(\theta_1,\dots,\theta_N)$, which we call the *pose*, and the radii in $r=(r_1,\dots,r_N)$.

The marked point of the last circle is the *tip*, written $z$. We reach it by walking along all the links, so it is their sum.

**Definition 1 (chain and tip).**

$$
z(\theta)=\sum_{k=1}^{N} r_k e^{i\theta_k}
$$

Let $m(t)$ be the position of the mouse at time $t$.

**Problem.** Given fixed $r$ and a mouse path $m(t)$ revealed only as time passes, choose $\theta(t)$ so that $z(\theta(t))$ follows $m(t)$.

The classical epicycles use constant angular speeds: circle $k$ starts at some angle $\varphi_k$ and turns at a speed $\omega_k$. The next proposition says why this cannot work, whatever the speeds are. Two people moving the mouse differently would see exactly the same tip, so the tip must be wrong for at least one of them.

**Proposition 1 (constant speeds fail).** Let $\theta_k(t)=\omega_k t+\varphi_k$, with $\omega_k,\varphi_k$ chosen in advance. Fix a time $t$ and two mouse paths $m_1,m_2$. Then at least one of the two tracking errors at time $t$ is at least $\tfrac12|m_1(t)-m_2(t)|$.

*Proof.* The tip $z(t)=\sum_k r_k e^{i(\omega_k t+\varphi_k)}$ is the same point for both paths. By the triangle inequality,

$$
|m_1(t)-m_2(t)| \le |m_1(t)-z(t)|+|z(t)-m_2(t)| \le 2\max_{j=1,2}|m_j(t)-z(t)|.
$$

Divide by 2. $\blacksquare$

So the angular velocities $\theta'=(\theta_1',\dots,\theta_N')$ must depend on the mouse. The tip has only two coordinates, so asking it to move in a certain way gives two equations for the $N$ unknown velocities. This generically leaves $N-2$ free dimensions.

We do not want to waste this freedom, because constant speeds are what makes epicycles look like epicycles. So we keep them as a *preference* instead of a rule: each circle has its own speed $\omega_k$, at which it would like to turn while the mouse is moving fast. We call these the *natural speeds* and collect them in the vector $\omega=(\omega_1,\dots,\omega_N)$. Section 5.3 scales them down when the mouse slows, and Section 6 stays as close to the result as the mouse allows.

A Fourier series contains the frequencies $\pm1,\pm2,\pm3,\dots$, so we use the same pattern. The base speed $\omega_0$ sets the overall pace.

**Definition 2 (natural speeds).**

$$
\omega=\omega_0(1,-1,2,-2,3,-3,\dots),\qquad
\omega_k=\omega_0(-1)^{k-1}\left\lceil \tfrac{k}{2}\right\rceil .
$$

## 3. Reachable set and radii

Before asking *how* the tip should move, we must know *where* it can go. If the mouse is at a point that the chain cannot reach, no control law will help. For fixed radii this is a purely geometric question, and its answer tells us how to choose the radii.

There are two obstacles. The tip cannot be farther from the center than the fully stretched chain, whose length is $R=r_1+\dots+r_N$. It may also be unable to come close to the center: if one link is longer than all the others together, the others cannot fold back far enough to cancel it. Let $r_{\max}$ be the longest radius. The others have total length $R-r_{\max}$, so the closest the tip can get in that case is

$$
r_{\max}-(R-r_{\max})=2r_{\max}-R .
$$

Write $\ell$ for this smallest distance, or $\ell=0$ if the number is negative. The next proposition says that these two obstacles are the only ones: every point between them is reachable.

**Proposition 2 (reachable set).** The set of tip positions is

$$
\lbrace z(\theta):\theta\in\mathbb{R}^N\rbrace=\lbrace z: \ell\le |z|\le R\rbrace,\qquad \ell=\max(0,2r_{\max}-R).
$$

*Proof.* Adding one constant to every $\theta_k$ rotates $z$ about the origin. So the reachable set is rotation invariant, and it is enough to find the set of values of $|z|$.

This set does not depend on the order of the links, so assume $r_1\le\dots\le r_N$. Let $R_n=r_1+\dots+r_n$, let $A_n$ be the set of distances reachable with the first $n$ links, and let

$$
\ell_n=\max(0,2r_n-R_n).
$$

Claim: $A_n=[\ell_n,R_n]$. We use induction on $n$.

*Base.* For $n=1$, $A_1=\lbrace r_1\rbrace$ and $\ell_1=2r_1-r_1=r_1=R_1$.

*Step.* Assume $A_{n-1}=[\ell_{n-1},R_{n-1}]$. Suppose the first $n-1$ links reach a point $w$ with $|w|=\sigma$. As $\theta_n$ makes a full turn, $|w+r_ne^{i\theta_n}|$ is continuous, lies between $|\sigma-r_n|$ and $\sigma+r_n$ by the triangle inequality, and attains both bounds. So it takes exactly the values in $[|\sigma-r_n|,\sigma+r_n]$. The endpoints vary continuously with $\sigma\in A_{n-1}$, an interval, so the union of these intervals is an interval:

$$
A_n=\left[\min_{\sigma\in A_{n-1}}|\sigma-r_n|,\quad R_{n-1}+r_n\right].
$$

The upper end is $R_n$. For the lower end there are two cases.

1. If $r_n>R_{n-1}$, the closest $\sigma$ is $R_{n-1}$. The minimum is $r_n-R_{n-1}=2r_n-R_n>0$, which is $\ell_n$.
2. If $r_n\le R_{n-1}$, then $2r_n-R_n=r_n-R_{n-1}\le 0$, so $\ell_n=0$. We must show that the minimum is $0$, i.e. $r_n\in A_{n-1}$. The upper bound $r_n\le R_{n-1}$ holds by assumption. For the lower bound, $r_{n-1}\le R_{n-1}$ gives $2r_{n-1}-R_{n-1}\le r_{n-1}\le r_n$, so $\ell_{n-1}\le r_n$.

Take $n=N$. $\blacksquare$

When $\ell>0$, the reachable set is a ring with a hole in the middle, and the tip would lose the mouse whenever it entered the hole. So we want radii with three properties:

1. **They look like epicycles:** circles that get smaller along the chain, visibly so at every step. The eye compares *ratios*, so we make each circle smaller than the previous one by the same factor. We start from the sizes $g_1=1$, ..., $g_N=q$, where the parameter $q$ is the size of the last circle relative to the first. A smaller $q$ gives more contrast, and $q=1$ gives equal circles.
2. **There is no hole:** the first circle, the largest, must not be too long. Let $S$ be the sum of the other sizes $g_2,\dots,g_N$. We limit the first size to $0.7S$ and call the result $\tilde g_1$. We refer to this limit as the *cap*.
3. **The chain reaches the whole window:** let $C$ be the distance from the center of the window to a corner. We scale all the sizes so that the total length is $R=1.2C$. The extra 20% keeps the chain from having to stretch out fully to reach a corner. A longer chain would have more slack, but larger circles.

A power law $k^{-p}$, which resembles the coefficients of many Fourier series, is a natural alternative for the first property. But its ratio between neighbors, $\left(\tfrac{k}{k+1}\right)^p$, tends to 1: the first circles dominate, and the last ones look all the same.

**Definition 3 (radii in the code).** Let

$$
g_k=q^{\frac{k-1}{N-1}},\qquad S=\sum_{k=2}^{N}g_k,\qquad \tilde g_1=\min(1,0.7S).
$$

Then

$$
R=1.2C,\qquad r_1=\frac{R\tilde g_1}{\tilde g_1+S},\qquad r_k=\frac{Rg_k}{\tilde g_1+S}\quad (k\ge 2).
$$

Let $\gamma=q^{1/(N-1)}$. Then $g_k=\gamma^{k-1}$, so $r_{k+1}/r_k=\gamma$ for all $k\ge2$, and also for $k=1$ when the cap does not act.

We now check that this choice does what we asked.

**Proposition 3 (no hole).** For every $N\ge5$ and $q\in[0.05,1]$, $r_{\max}=r_1\le\tfrac{7}{17}R$. So the reachable set is the full disk $|z|\le R$.

*Proof.* The function $x\mapsto x/(x+S)$ is increasing and $\tilde g_1\le 0.7S$, so

$$
\frac{r_1}{R}=\frac{\tilde g_1}{\tilde g_1+S}\le\frac{0.7S}{1.7S}=\frac{7}{17}<\frac12 .
$$

It remains to check that $r_1$ is the largest radius. Since $g_k$ is nonincreasing, it is enough that $\tilde g_1\ge g_2=\gamma$. If $\tilde g_1=1$ this is clear. Otherwise $\tilde g_1=0.7S$. Since $N\ge5$ and $q\ge0.05$, we have $\gamma\ge0.05^{1/4}>0.47$, so

$$
\frac{0.7S}{\gamma}=0.7\left(1+\gamma+\dots+\gamma^{N-2}\right)\ge 0.7\left(1+0.47+0.47^2+0.47^3\right)>1.25>1 .
$$

So $2r_{\max}<R$, and Proposition 2 gives $\ell=0$. $\blacksquare$

It is fair to ask how often the cap is really needed. Within the ranges of the sliders, only for the shortest chains with the strongest contrast.

**Proposition 4 (where the cap acts).** For $q\in[0.05,1]$:

1. If $N\ge7$, the cap never acts.
2. If $N\ge6$, there is no hole even without the cap.
3. If $N=5$ and $q=0.05$, there would be a hole without the cap.

*Proof.* The cap acts iff $0.7S<1$, i.e. $S<10/7\approx1.4286$. Without the cap the sizes are $1,g_2,\dots,g_N$, the largest is 1, and by Proposition 2 there is a hole iff $S<1$.

$S$ is nondecreasing in $q$. It also increases with $N$: going from $N$ to $N+1$ changes the exponent of term $k$ from $\tfrac{k-1}{N-1}$ to the smaller $\tfrac{k-1}{N}$, which does not decrease the term because $q\le1$, and it adds one positive term. So the minimum of $S$ over all chains with at least $N$ circles is its value at $N$ and $q=0.05$:

$$
S\approx0.852\ (N=5),\qquad S\approx1.158\ (N=6),\qquad S\approx1.467\ (N=7).
$$

The value at $N=7$ is above $10/7$, which proves 1. The value at $N=6$ is above 1, which proves 2. The value at $N=5$ is below 1, which proves 3. $\blacksquare$

On the slider grid (step 0.05), the cap acts only at $N=5$ with $q\le0.15$ and at $N=6$ with $q=0.05$.

**Remark (why cap below the no-hole limit).** Suppose $r_1=\sum_{k\ge2}r_k$. There is no hole, but $z=0$ forces $|\sum_{k\ge2}r_ke^{i\theta_k}|=\sum_{k\ge2}r_k$. This is equality in the triangle inequality, so all links are aligned: the center is reachable only in a singular pose (Section 8). The factor $0.7$ excludes this case.

The outer limit $|z|\le R$ needs a safeguard too. If the mouse is too far away, we aim instead at the point in the same direction at distance $0.98R$. We stop slightly short of $R$ because the chain could only reach $R$ itself fully stretched, a pose that Section 8 shows to be a bad one. The resulting target is the *clamped mouse* $\bar m$.

**Definition 4 (clamped mouse).**

$$
\bar m=m\cdot\min\left(1,\frac{0.98R}{|m|}\right)\quad(m\ne0),\qquad \bar m=0\quad(m=0).
$$

Inside the window $|m|\le C=\tfrac56R<0.98R$, so $\bar m=m$. The clamp only matters if the stored mouse position lies outside the window, for example during a drag or after the window shrinks.

## 4. Kinematics

We know that a suitable pose exists for every point of the window. The direct approach would be to solve $z(\theta)=m$ for $\theta$ at every frame. This is awkward: the equation is nonlinear and has infinitely many solutions, and two consecutive frames could pick very different ones, so the circles would jump.

Robotics suggests working with *velocities* instead. The relation between the angular velocities $\theta'$ and the tip velocity $z'$ is linear, and integrating a velocity gives a continuous motion with no jumps. This is known as *resolved motion rate control* [1].

To find the relation, differentiate Definition 1 along $\theta(t)$:

$$
z'=\sum_{k=1}^{N} r_k i e^{i\theta_k}\theta_k' .
$$

Each circle contributes its own term. Let $u_k$ be the velocity that the tip gets when circle $k$ turns alone at 1 rad/s. It is perpendicular to link $k$ and has length $r_k$, so long links move the tip faster. The matrix with these vectors as columns is the *Jacobian* $J$. It depends on the pose.

Since $ie^{i\theta}=-\sin\theta+i\cos\theta$, define

$$
u_k=r_k\begin{pmatrix}-\sin\theta_k\\ \cos\theta_k\end{pmatrix},\qquad
J(\theta)=\begin{pmatrix}u_1&u_2&\cdots&u_N\end{pmatrix}.
$$

Then

$$
z'=J(\theta)\theta' .
$$

We will also need to know how well the chain can move the tip in each direction. Take a unit vector $n$. The component along $n$ of the velocity given by circle $k$ is $n^Tu_k$, and the sum of the squares of these components is

$$
\sum_k(n^Tu_k)^2=n^T\left(\sum_ku_ku_k^T\right)n .
$$

A large value means that the circles together can easily move the tip along $n$; zero means that they cannot do it at all. The $2\times2$ matrix in parentheses contains this information for all directions at once. It is the *Gram matrix* $M=JJ^T$. It is symmetric, so it has three distinct entries, which we call $a$, $b$ and $c$:

$$
M=JJ^T=\sum_{k=1}^{N}u_ku_k^T=\begin{pmatrix}a&b\\ b&c\end{pmatrix},
$$

$$
a=\sum_k r_k^2\sin^2\theta_k,\qquad b=-\sum_k r_k^2\sin\theta_k\cos\theta_k,\qquad c=\sum_k r_k^2\cos^2\theta_k .
$$

The *trace* $\mathrm{tr}M$ is the sum of the diagonal entries of $M$, which is also the sum of its two eigenvalues. Since $\sin^2\theta_k+\cos^2\theta_k=1$,

$$
\mathrm{tr}M=a+c=\sum_kr_k^2=|r|^2 .
$$

This does not depend on $\theta$. The total ability to move is fixed by the radii, and the pose only decides how it is shared between the directions. Section 8 uses this fact.

## 5. Mouse smoothing and error dynamics

We can now turn angular velocities into a tip velocity. The next question is which tip velocity to ask for. Making a system follow a moving reference is the central problem of control theory, so we take two standard tools from there: a filter that cleans up the reference, and a law that combines feedforward with feedback.

### 5.1 Why smooth the mouse

To follow the mouse we would like to use its velocity. But the mouse is only known at separate instants, and between two of them it can jump by many pixels, so it has no usable derivative. Differences of consecutive positions would give a jerky velocity, and the circles would jerk with it.

So the tip does not follow $\bar m$ directly. It follows a *smoothed mouse* $s$, a point that is pulled towards $\bar m$ like a mass on a spring with friction. Its velocity $s'$ is part of the state of the system, so it is always available and never has to be estimated.

A spring with too little friction overshoots and oscillates around its target. With too much friction it is slow. The boundary between the two cases is called *critical damping*: the fastest return without oscillation. This leaves a single parameter, the *smoothing rate* $\kappa$. A larger $\kappa$ means a stiffer spring that stays closer to the mouse and smooths less.

**Definition 5 (smoothed mouse).**

$$
s''=\kappa^2(\bar m-s)-2\kappa s' .
$$

The characteristic polynomial is $x^2+2\kappa x+\kappa^2=(x+\kappa)^2$, with a double root at $-\kappa$ (critical damping).

The next result makes "no overshoot" precise. The smoothed mouse is a weighted average of where it started and where the mouse has been, so it never leaves the region spanned by those points. In particular, it never asks the chain to go outside a disk that contains them.

**Proposition 5 (no overshoot from rest).** If $s'(0)=0$, then

$$
s(t)=(1+\kappa t)e^{-\kappa t}s(0)+\int_0^t \kappa^2xe^{-\kappa x}\bar m(t-x)dx ,
$$

and $s(t)$ lies in the closed convex hull of $s(0)$ and the past values of $\bar m$.

*Proof.* The function $(1+\kappa t)e^{-\kappa t}$ solves the homogeneous equation with value 1 and derivative 0 at $t=0$. The function $g(t)=\kappa^2te^{-\kappa t}$ solves it with $g(0)=0$, $g'(0)=\kappa^2$. Variation of constants gives the formula. Both weights are nonnegative, and

$$
\int_0^t\kappa^2xe^{-\kappa x}dx=1-(1+\kappa t)e^{-\kappa t},
$$

so the total weight is 1. $\blacksquare$

Smoothing has a price: an average of past positions is always a little behind. For a mouse moving at a constant velocity $V$ we can compute exactly how much.

**Proposition 6 (smoothing lag).** If $\bar m(t)=m_0+Vt$ with constant $V\in\mathbb{R}^2$, then $\bar m(t)-s(t)\to 2V/\kappa$.

*Proof.* Try $s=\bar m-c_0$ with $c_0$ constant. Then $s'=V$, $s''=0$, and the equation reads $0=\kappa^2c_0-2\kappa V$, so $c_0=2V/\kappa$. Any other solution differs by a homogeneous one, $(A+Bt)e^{-\kappa t}\to0$. $\blacksquare$

### 5.2 Why combine feedforward and feedback

Let $e=s-z$ be the *tip error*, the vector from the tip to the smoothed mouse. We look for a tip velocity $v$ that brings $e$ to zero and keeps it there. There are two natural candidates, and each one fails alone:

- **Feedback only,** $v=\lambda e$: move towards the target, faster when the error is larger. If the target moves at a constant velocity $V$, then $e'=V-\lambda e$, which settles at $e=V/\lambda$ and not at zero. The tip always stays behind.
- **Feedforward only,** $v=s'$: copy the velocity of the target. Then $e'=0$, so an error that already exists is never corrected.

Their sum has neither problem: the feedforward term follows the motion, and the feedback term removes the error that is left. The parameter $\lambda>0$, the *eagerness*, is the rate at which this happens.

**Definition 6 (desired tip velocity).**

$$
v=s'+\lambda(s-z)=s'+\lambda e .
$$

**Proposition 7 (error decay).** While $z'=v$ holds exactly, $e'=-\lambda e$, so $e(t)=e^{-\lambda t}e(0)$.

*Proof.* $e'=s'-z'=s'-(s'+\lambda e)=-\lambda e$. $\blacksquare$

The total error splits as $\bar m-z=(\bar m-s)+e$. The first term is the smoothing lag, and the second decays at rate $\lambda$. So once the tip has caught up with $s$, what we see on the screen as delay comes from the smoothing.

### 5.3 When should the circles turn?

The natural speeds are a preference, and we are free to decide how strong it is at each moment. If it always had full strength, the circles would keep turning under a still mouse (Appendix A). We want them to rest, so the preference must disappear when the mouse stops.

The simplest way is a switch: natural speeds on while the mouse moves, off when it stops. But a switch makes the angular velocities jump, and it needs a rule to decide what counts as stopped. We use a dimmer instead: a factor between 0 and 1 that grows smoothly with the speed of the mouse. We call it the *activity* and write it $\zeta$.

Which speed should it look at? The mouse itself has no usable velocity (Section 5.1), but the smoothed mouse does: $s'$ is part of the state and changes continuously. When the mouse stops, $s'$ fades out over a time of order $1/\kappa$, so the circles slow down gradually and not at once.

It remains to choose the shape of the factor. It must be 0 at speed 0, increase with the speed, and never exceed 1, so that a very fast mouse does not make the circles want to spin faster than their natural speeds. The function $x/(x+V_{1/2})$ does this with one parameter, the *half-activity speed* $V_{1/2}$: the speed at which the factor is $\tfrac12$. We multiply the natural speeds by this factor and call the result the *wanted speeds* $\hat\omega$.

**Definition 7 (activity and wanted speeds).** With $V_{1/2}=200$ px/s,

$$
\zeta=\frac{|s'|}{|s'|+V_{1/2}}\in[0,1),\qquad \hat\omega=\zeta\omega .
$$

For example, $\zeta=\tfrac13$ at 100 px/s, $\tfrac12$ at 200 px/s and $\tfrac{10}{11}$ at 2000 px/s.

For a slow mouse, $\zeta\approx|s'|/V_{1/2}$. The wanted turning is then proportional to the *distance* travelled and not to the time spent, as if the mouse were winding the circles by hand. The next result makes this a bound that holds at every speed.

**Proposition 8 (turning is paid for by distance).** Let $\Lambda$ be the length of the path of $s$ during a time interval. The angle that circle $k$ wants to turn on its own during that interval is at most

$$
\int|\hat\omega_k|dt\le\frac{|\omega_k|}{V_{1/2}}\Lambda .
$$

*Proof.* Since $\zeta\le|s'|/V_{1/2}$, we have $|\hat\omega_k|=\zeta|\omega_k|\le|\omega_k||s'|/V_{1/2}$. Integrate, and use $\Lambda=\int|s'|dt$. $\blacksquare$

With $\omega_0=0.3$ rad/s and $N=20$, the fastest circles have $|\omega_k|=3$ rad/s, so 100 px of travel allow at most 1.5 rad of wanted turning. The *actual* turning also includes what is needed to move the tip.

## 6. The constrained minimization

We now know the tip velocity $v$ that we want, and Section 4 says that the angular velocities must satisfy $J\theta'=v$. These are two equations with $N$ unknowns, so in general there are infinitely many solutions, and they all move the tip in the same way. We need a rule to choose one.

This is where the wanted speeds $\hat\omega$ come in. Among all the motions that satisfy the mouse, we take the one closest to $\hat\omega$. In other words, the mouse is a *constraint*, which must be satisfied, and the epicycle look is an *objective*, which is satisfied as well as possible.

We measure closeness by the sum of squares $|\theta'-\hat\omega|^2$. There are three reasons: the solution is unique, it has a simple formula, and it depends smoothly on the pose as long as $M$ is invertible, so the circles do not jump. The factor $\tfrac12$ below only simplifies the derivative.

**Definition 8 (control law).** Given $\theta$, $v$ and $\hat\omega$, choose $x=\theta'$ as the solution of

$$
\min_{x\in\mathbb{R}^N}\quad \tfrac12|x-\hat\omega|^2\qquad\text{subject to}\qquad Jx=v .
$$

This is a quadratic function with linear constraints, so the method of Lagrange multipliers gives the solution in closed form. There is one multiplier for each constraint, collected in a vector $\eta\in\mathbb{R}^2$. The result reads naturally from right to left: $J\hat\omega$ is the tip velocity that the wanted speeds would produce, $v-J\hat\omega$ is what is missing, and the last term is the smallest correction that supplies it.

**Theorem 1.** If $M=JJ^T$ is invertible, the problem has exactly one solution:

$$
\theta'=\hat\omega+J^TM^{-1}(v-J\hat\omega).
$$

*Proof.*

*Feasibility.* If $M$ is invertible, $J$ has rank 2, so $Jx=v$ has solutions.

*Stationarity.* With a multiplier $\eta\in\mathbb{R}^2$, the Lagrangian is

$$
L(x,\eta)=\tfrac12|x-\hat\omega|^2-\eta^T(Jx-v).
$$

Its gradient in $x$ vanishes when

$$
x-\hat\omega-J^T\eta=0\quad\Longleftrightarrow\quad x=\hat\omega+J^T\eta .
$$

Insert this into the constraint:

$$
v=Jx=J\hat\omega+JJ^T\eta=J\hat\omega+M\eta\quad\Longrightarrow\quad \eta=M^{-1}(v-J\hat\omega).
$$

So the only stationary point is $\hat x=\hat\omega+J^TM^{-1}(v-J\hat\omega)$.

*Global minimum and uniqueness.* Let $x$ be any feasible point and $y=x-\hat x$. Then $Jy=v-v=0$. Since $\hat x-\hat\omega=J^T\eta$,

$$
(\hat x-\hat\omega)^Ty=\eta^TJy=0 .
$$

Therefore

$$
|x-\hat\omega|^2=|(\hat x-\hat\omega)+y|^2=|\hat x-\hat\omega|^2+|y|^2\ge|\hat x-\hat\omega|^2,
$$

with equality iff $y=0$. $\blacksquare$

The proof uses nothing about $\hat\omega$ except that it is a given vector. The same holds for Propositions 9 to 13, so they are valid for any activity, including $\zeta=1$.

Although there are $N$ unknowns, the only matrix to invert is the $2\times2$ matrix $M$. This is what makes the method cheap.

**Explicit form.** With $w=v-J\hat\omega=(w_x,w_y)$,

$$
\eta=\frac{1}{ac-b^2}\begin{pmatrix}cw_x-bw_y\\ aw_y-bw_x\end{pmatrix},\qquad
\theta_k'=\hat\omega_k+r_k(-\eta_x\sin\theta_k+\eta_y\cos\theta_k).
$$

## 7. Tracking part and free part

Theorem 1 gives the motion, but it does not show how the circles can turn on their own without disturbing the tip. For that we separate the formula into two parts: one that moves the tip and one that does not.

The second part exists because the arm is redundant. If $Jy=0$, then turning the circles with velocities $y$ leaves the tip where it is, because their effects cancel out. Your own arm can do this: with the hand resting on a table and the shoulder still, the elbow can still move. The set of all such $y$ is the *kernel* of $J$, written $\ker J$. In robotics it is called the null space, and using it for a secondary goal is a classical technique [2]. Our secondary goal is to turn at the wanted speeds.

Two matrices do the separation. The *pseudoinverse* $J^+$ turns a tip velocity into the smallest angular velocity that produces it. The matrix $P$ takes any angular velocity and keeps only the part that does not move the tip. Assume in this section that $M$ is invertible, and define

$$
J^+=J^TM^{-1},\qquad P=I-J^+J .
$$

**Proposition 9 (decomposition).**

$$
\theta'=J^+v+P\hat\omega,\qquad (J^+v)\perp(P\hat\omega),
$$

and $P$ is the orthogonal projector onto $\ker J$, which has dimension $N-2$.

*Proof.* Expand Theorem 1:

$$
\theta'=\hat\omega+J^+v-J^+J\hat\omega=J^+v+(I-J^+J)\hat\omega .
$$

*$P$ is an orthogonal projector.* $J^+J=J^TM^{-1}J$ is symmetric because $M$ is. Also $JJ^+=MM^{-1}=I$, so $(J^+J)^2=J^+(JJ^+)J=J^+J$. Hence $P^T=P$ and $P^2=I-2J^+J+J^+J=P$.

*Its range is $\ker J$.* $JP=J-JJ^+J=J-J=0$, so the range lies in $\ker J$. Conversely, if $Jy=0$ then $Py=y$. The rank of $J$ is 2, so $\dim\ker J=N-2$.

*Orthogonality.* $(J^+v)^TP\hat\omega=v^TM^{-1}JP\hat\omega=0$. $\blacksquare$

- $J^+v$ is the smallest angular velocity that moves the tip as required.
- $P\hat\omega$ is an internal motion: $J(P\hat\omega)=0$, so it does not move the tip.

Since $\hat\omega=\zeta\omega$, the law can be written as

$$
\theta'=J^+v+\zeta P\omega .
$$

The two terms have separate roles. The *tracking part* $J^+v$ makes the tip follow the mouse, and it is always fully on. The *free part* $\zeta P\omega$ gives the epicycle look, and the activity acts only on it. So dimming the natural speeds costs no accuracy: in an undamped pose $z'=v$ for every value of $\zeta$.

When the mouse stops, both parts fade: $\zeta\to0$ because $s'\to0$, and $v=s'+\lambda e\to0$ if the tip error also vanishes. Section 9 turns this into a proof.

## 8. Singular poses and damping

### 8.1 When the formula breaks

Everything so far needs $M$ to be invertible. To see what happens when it is not, imagine the chain fully stretched. Every link points in the same direction, and turning any of them moves the tip sideways. No circle can move the tip along the chain, not even a little. If the mouse asks for exactly that motion, no angular velocity can provide it. Such a pose is called *singular*.

A pose that is only close to singular is a problem as well. The motion is then possible, but it needs enormous angular velocities, and on the screen the circles would suddenly spin.

The first step is to recognize these poses. The next result shows that a stretched chain is the typical case: the chain is singular exactly when all its links are parallel, some of them possibly folded back.

**Proposition 10.**

$$
\det M=\sum_{1\le j<k\le N}r_j^2r_k^2\sin^2(\theta_k-\theta_j).
$$

So $\det M=0$ iff all links are parallel: $\theta_k-\theta_j\in\pi\mathbb{Z}$ for all $j,k$.

*Proof.* Write $u_k=(x_k,y_k)$. By Lagrange's identity,

$$
ac-b^2=\left(\sum_kx_k^2\right)\left(\sum_ky_k^2\right)-\left(\sum_kx_ky_k\right)^2=\sum_{j<k}(x_jy_k-x_ky_j)^2 ,
$$

and

$$
x_jy_k-x_ky_j=r_jr_k(-\sin\theta_j\cos\theta_k+\sin\theta_k\cos\theta_j)=r_jr_k\sin(\theta_k-\theta_j).
$$

A sum of squares is zero iff every term is zero, and $r_jr_k>0$. $\blacksquare$

In a singular pose every link has direction $\pm(\cos\psi,\sin\psi)$ for one angle $\psi$. Every $u_k$ is then a multiple of $(-\sin\psi,\cos\psi)$: the tip can move perpendicular to the links but not along them. The tip is then at a distance $|\sum_k\pm r_k|$ from the center, for some choice of signs.

### 8.2 Damping

To react *before* the pose becomes singular, we need to measure how close it is. Let $\mu$ be the smallest eigenvalue of $M$. By Section 4, it measures how easily the tip moves in its most difficult direction. It is zero in a singular pose and small near one.

**Smallest eigenvalue.** The eigenvalues of $M$ are the roots of $x^2-(a+c)x+(ac-b^2)$, so

$$
\mu=\frac{a+c}{2}-\sqrt{\left(\frac{a-c}{2}\right)^2+b^2}.
$$

The remedy is to give up a little accuracy in exchange for reasonable speeds. We add a small number $d>0$, the *damping*, to the diagonal of $M$ before inverting it, so that the matrix is never close to singular. In statistics and numerical analysis this is known as Tikhonov or ridge regularization. In robotics it is called *damped least squares* [3, 4]. (It is unrelated to the friction of the spring in Section 5, which is also called damping.)

Damping makes the tip less accurate, so we want it only where it is needed. We choose a threshold $\tau$. When $\mu\ge\tau$ there is no damping, and the law of Section 6 is used unchanged. When $\mu$ falls below $\tau$, the damping grows smoothly from $0$ up to $\tau$, which it reaches in a singular pose.

**Definition 9 (damping).** With threshold $\tau=0.02|r|^2$,

$$
d=\tau\left(1-\frac{\mu}{\tau}\right)^2\quad\text{if }\mu<\tau,\qquad d=0\quad\text{if }\mu\ge\tau,
$$

$$
\theta'=\hat\omega+J^T(M+dI)^{-1}(v-J\hat\omega).
$$

Since $\mathrm{tr}M=|r|^2$, the test $\mu<\tau$ means that the smallest eigenvalue is below 2% of the sum of both. For $\mu\ge\tau$ this is exactly the law of Theorem 1.

Adding a number to a diagonal may look like a numerical trick, but it also solves a meaningful problem. The mouse stops being a strict constraint and becomes a second objective, in competition with the wanted speeds. The damping $d$ sets the balance between them.

**Proposition 11 (what the damping solves).** For $d>0$, the damped $\theta'$ is the unique minimizer over $\mathbb{R}^N$ of

$$
F(x)=\tfrac12|x-\hat\omega|^2+\frac{1}{2d}|Jx-v|^2 .
$$

*Proof.* $F$ is strictly convex and quadratic, so its only minimizer is its stationary point. Put $y=x-\hat\omega$ and $w=v-J\hat\omega$, so $Jx-v=Jy-w$. Then $\nabla F=0$ reads

$$
y+\tfrac1dJ^T(Jy-w)=0\quad\Longleftrightarrow\quad (dI+J^TJ)y=J^Tw .
$$

The vector $y=J^T(M+dI)^{-1}w$ solves this, because

$$
(dI+J^TJ)J^T=dJ^T+J^TM=J^T(M+dI). \qquad\blacksquare
$$

The hard constraint $Jx=v$ becomes a penalty.

The next two results describe the exchange: first what we gain, then what we pay. The gain is that the circles can no longer spin arbitrarily fast. Their departure from the wanted speeds is at most a fixed multiple of the missing tip velocity $v-J\hat\omega$.

**Proposition 12 (bounded speeds).** In every pose, the smallest eigenvalue of $M+dI$ is $\mu+d\ge\tfrac34\tau$, and

$$
|\theta'-\hat\omega|\le\frac{2}{\sqrt{3\tau}}|v-J\hat\omega| .
$$

*Proof.* If $\mu\ge\tau$, then $d=0$ and $\mu+d\ge\tau$. If $\mu<\tau$, put $x=\mu/\tau\in[0,1)$:

$$
\frac{\mu+d}{\tau}=x+(1-x)^2=x^2-x+1=\left(x-\tfrac12\right)^2+\tfrac34\ge\tfrac34 .
$$

For the second bound, the singular values of $J^T(M+dI)^{-1}$ are $\sqrt{\mu_i}/(\mu_i+d)$, where $\mu_1,\mu_2$ are the eigenvalues of $M$. Then

$$
\frac{\sqrt{\mu_i}}{\mu_i+d}\le\frac{1}{\sqrt{\mu_i+d}}\le\frac{1}{\sqrt{3\tau/4}}=\frac{2}{\sqrt{3\tau}} .\qquad\blacksquare
$$

The price is that the tip no longer moves exactly at the velocity $v$. Call the difference $\delta$. It enters the error equation as a disturbance, against which the feedback term has to work.

**Proposition 13 (price of the damping).** With damping,

$$
z'=v-\delta,\qquad \delta=d(M+dI)^{-1}(v-J\hat\omega),\qquad e'=-\lambda e+\delta .
$$

*Proof.* With $w=v-J\hat\omega$, and $M=(M+dI)-dI$,

$$
J\theta'=J\hat\omega+M(M+dI)^{-1}w=J\hat\omega+w-d(M+dI)^{-1}w=v-\delta ,
$$

and $e'=s'-z'=s'-v+\delta=-\lambda e+\delta$. $\blacksquare$

So the exponential decay of Proposition 7 is guaranteed only while $\mu\ge\tau$.

**Observed.** For $N=20$, $q=0.1$, no step was damped on the circle and on the smooth curve of Section 13, and $|e|$ stayed near 4 px. On the corner jumps 1.7% of the steps were damped, and $|e|$ reached 14 px. Short chains are more delicate. For $N=5$, $q=0.05$, 14% of the steps were damped on the circle, and $|e|$ reached 22 px there and 45 px on the smooth curve.

## 9. Coming to rest

We designed the activity so that the circles rest when the mouse does. But the natural speeds are only part of the motion. The tracking part could in principle keep the circles moving, especially in damped poses, where Proposition 7 does not apply. So we need a proof. We also want to know where the tip and the circles end up.

### 9.1 The circles always stop

Assume that the mouse stops, so that $\bar m$ is constant from time $0$ on. The filter then brings $s$ to $\bar m$, and $s'$ decays exponentially. Everything in the law that is not caused by the tip error is proportional to $s'$ or to $\zeta$, so it dies out as well. What is left is the tip error $e$, which the feedback pushes towards zero.

To control this last part we use a standard idea from dynamical systems. We look for a quantity that behaves like an energy: it is never negative, and every motion of the circles uses some of it up. If there is only a finite amount, the motion cannot go on forever. Such a quantity is called a *Lyapunov function*. Ours is $E=\tfrac12|e|^2$, half the squared tip error.

It is convenient to give names to two objects. Let $G$ be the matrix that turns a tip velocity into angular velocities in Definition 9, and let $K$ be the constant from Proposition 12:

$$
G=J^T(M+dI)^{-1},\qquad K=\frac{2}{\sqrt{3\tau}},\qquad |Gx|\le K|x|\ \text{ for all }x\in\mathbb{R}^2 .
$$

In an undamped pose $G$ is the pseudoinverse $J^+$.

**Theorem 2 (rest).** Let $\bar m$ be constant for $t\ge0$, and let $\theta$ follow the law of Definition 9.

1. In all cases $\theta'(t)\to0$.
2. If the trajectory also stays in a region $\mu\ge\mu_0>0$, then $z\to\bar m$, every circle turns through a finite total angle, and the pose converges.

*Proof.*

*Splitting the motion.* Insert $v=s'+\lambda e$ and $\hat\omega=\zeta\omega$ into Definition 9:

$$
\theta'=\lambda Ge+b,\qquad b=\zeta(I-GJ)\omega+Gs' .
$$

*The term $b$ dies out.* The matrix $GJ=J^T(M+dI)^{-1}J$ is symmetric, with eigenvalues $\mu_i/(\mu_i+d)\in[0,1]$ and $0$. So $|(I-GJ)\omega|\le|\omega|$. With $\zeta\le|s'|/V_{1/2}$,

$$
|b|\le\left(\frac{|\omega|}{V_{1/2}}+K\right)|s'| .
$$

Since $\bar m$ is constant, $s-\bar m=(A+Bt)e^{-\kappa t}$ for constant vectors $A,B$, so $s'$ decays exponentially. Hence $b\to0$, and both $|b|$ and $|b|^2$ have finite integrals over $[0,\infty)$.

*The tip error.* Let $Q=JG=M(M+dI)^{-1}$, which is symmetric with eigenvalues $\mu_i/(\mu_i+d)\ge0$. Then

$$
e'=s'-J\theta'=-\lambda Qe+f,\qquad f=s'-Jb .
$$

The entries of $J$ are bounded, so $|f|$ is at most a constant times $|s'|$ and has a finite integral. Since $e^TQe\ge0$, the error $|e|$ can grow only through $f$, so it stays bounded: $|e(t)|\le E_1$, where $E_1=|e(0)|+\int_0^\infty|f|dt$.

*Motion uses up the energy.* Let $p=Ge$, so that $\theta'=\lambda p+b$. By Proposition 12 the eigenvalues of $M+dI$ are at least $\tfrac34\tau=1/K^2$, and $M$ and $(M+dI)^{-1}$ commute, so

$$
|p|^2=e^T(M+dI)^{-1}M(M+dI)^{-1}e\le K^2e^TQe .
$$

Therefore

$$
E'=e^Te'=-\lambda e^TQe+e^Tf\le-\frac{\lambda}{K^2}|p|^2+E_1|f| .
$$

Integrate from $0$ to $t$ and use $E\ge0$:

$$
\frac{\lambda}{K^2}\int_0^\infty|p|^2dt\le E(0)+E_1\int_0^\infty|f|dt<\infty .
$$

*Conclusion of 1.* The derivatives $\theta'$ and $e'$ are bounded, and $G$ is a periodic, Lipschitz function of $\theta$. So $|p|^2$ is uniformly continuous. A nonnegative, uniformly continuous function with a finite integral tends to 0. So $p\to0$, and $\theta'=\lambda p+b\to0$.

*Conclusion of 2.* If $\mu\ge\mu_0$, then $d\le\tau$ gives $e^TQe\ge\gamma_0|e|^2$ with $\gamma_0=\mu_0/(\mu_0+\tau)>0$. So

$$
|e|'\le-\lambda\gamma_0|e|+|f|
$$

wherever $e\ne0$. Since $|f|$ decays exponentially, so does $|e|$. Then $e\to0$ and $z=s-e\to\bar m$. Finally $|\theta'|\le\lambda K|e|+|b|$ has a finite integral. So every $\int|\theta_k'|dt$ is finite, and $\theta(t)$ converges. $\blacksquare$

The energy argument would fail with $\zeta=1$: the term $b$ would then contain $(I-GJ)\omega$ at full strength and would not die out.

### 9.2 Where it stops

The theorem does not say *which* pose the chain stops in. To see what is possible, we look for the *equilibria*: the states $(s,s',\theta)$ that do not change.

**Proposition 14 (rest poses).** Let $\bar m$ be constant.

1. The state is an equilibrium iff $s=\bar m$, $s'=0$ and $G(\bar m-z)=0$.
2. If $\mu>0$, the last condition is equivalent to $z=\bar m$.
3. If $\mu=0$, it is equivalent to $\bar m-z$ being parallel to the links.

*Proof.* The smoothed mouse is constant iff $s'=0$ and $s=\bar m$. Then $\zeta=0$, $\hat\omega=0$ and $v=\lambda(\bar m-z)$, so $\theta'=\lambda G(\bar m-z)$. This proves 1. Since $M+dI$ is invertible and commutes with $M$, $Gx=0$ iff $|Gx|^2=x^T(M+dI)^{-1}M(M+dI)^{-1}x=0$ iff $Mx=0$. If $\mu>0$, this means $x=0$. If $\mu=0$, the pose is singular, and by Section 8.1 all $u_k$ are perpendicular to the links, so $Mx=0$ iff $x$ is parallel to them. $\blacksquare$

Three consequences:

- **Any pose will do.** Every nonsingular pose with the tip on the mouse is a rest pose. By Section 7 these poses form a family of dimension $N-2$ around each of them, and the chain simply stops in the one it has reached. The final pose therefore depends on the path of the mouse and not only on its last position.
- **Damping does no harm at rest.** In a damped pose with $\mu>0$ the chain can only rest with the tip exactly on the mouse. With $\zeta=1$ this is not so (Appendix A.2).
- **One exception remains.** In an exactly singular pose the tip could rest away from the mouse, with the error pointing along the links. We have not excluded this case, but it did not occur in the simulations.

**Observed (rest).** In 600 runs (40 for each combination of $N\in\lbrace5,6,12,20,60\rbrace$ and $q\in\lbrace0.05,0.1,1\rbrace$), the mouse appeared at a random point of the window and stayed there. In every run all circles were below $10^{-3}$ rad/s after at most 3.2 s. At the end the tip was on the mouse up to rounding (less than $10^{-10}$ px). This includes 13 runs, all with $N=5$ or $6$, that passed through damped poses.

The time to rest is governed mostly by $\kappa$: for $N=20$, $q=0.1$ it was at most 2.9 s with $\kappa=5$ and 1.6 s with $\kappa=10$.

**Observed (path dependence).** For $N=20$, $q=0.1$, the mouse went from one point to a second one and back to the first, resting at each. The tip returned to the same place, but one of the circles ended about 3 rad away from its earlier angle.

## 10. Discretization and algorithm

So far time has been continuous. A computer advances in steps, and each step introduces a small error. This section describes the steps and checks two things: that they do not destabilize the motion, and how far they move the tip from its ideal position.

The time step $h$ is fixed at $1/240$ s and does not depend on the screen. A 60 Hz screen and a 144 Hz screen therefore run the same equations with the same step, and only the number of steps per frame changes.

A subscript $n$ denotes the value after $n$ steps, and $\nu$ is the discrete version of the velocity $s'$. Each step first updates the smoothed mouse, then computes the desired tip velocity and the wanted speeds, and finally turns the circles:

$$
\begin{aligned}
\nu_{n+1}&=\nu_n+h\left[\kappa^2(\bar m_n-s_n)-2\kappa\nu_n\right]\\
s_{n+1}&=s_n+h\nu_{n+1}\\
v_n&=\nu_{n+1}+\lambda(s_{n+1}-z_n)\\
\hat\omega_n&=\frac{|\nu_{n+1}|}{|\nu_{n+1}|+V_{1/2}}\omega\\
\theta_{n+1}&=\theta_n+h\theta'(\theta_n,v_n,\hat\omega_n)
\end{aligned}
$$

The mouse filter is semi-implicit Euler (the position uses the new velocity), and the angles use explicit Euler.

**The smoothed mouse.** A step that is too large can make a stable equation oscillate or even blow up. What matters is the product $\alpha=h\kappa$, which compares the step with the reaction time $1/\kappa$ of the spring. One step multiplies the state by a fixed matrix, so the filter is stable when the eigenvalues of that matrix are smaller than 1 in absolute value.

**Proposition 15 (stability of the discrete filter).** Let $\alpha=h\kappa$. For $0<\alpha<\tfrac12$, the discrete filter has two distinct real eigenvalues in $(0,1)$, so it is stable and its modes do not oscillate.

*Proof.* For $\bar m=0$ and $\xi_n=h\nu_n$, the first two lines give

$$
\begin{pmatrix}\xi_{n+1}\\ s_{n+1}\end{pmatrix}=
\begin{pmatrix}1-2\alpha&-\alpha^2\\ 1-2\alpha&1-\alpha^2\end{pmatrix}
\begin{pmatrix}\xi_n\\ s_n\end{pmatrix}.
$$

The trace is $T=2-2\alpha-\alpha^2$, and the determinant is

$$
\Delta=(1-2\alpha)(1-\alpha^2)+\alpha^2(1-2\alpha)=1-2\alpha .
$$

The discriminant is

$$
T^2-4\Delta=(4-8\alpha+4\alpha^3+\alpha^4)-(4-8\alpha)=\alpha^3(4+\alpha)>0 ,
$$

so the eigenvalues are real and distinct. Let $\chi(x)=x^2-Tx+\Delta$. Since $\Delta>0$ and $T>0$, both eigenvalues are positive. Since $\chi(1)=1-T+\Delta=\alpha^2>0$, both lie on the same side of 1. Their product is $\Delta<1$, so that side is below 1. $\blacksquare$

On the sliders $\alpha\le40/240=1/6$. Critical damping holds only in the limit $h\to0$; at finite $h$ the filter is slightly overdamped.

**The tip.** The continuous law gives $e'=-\lambda e$ exactly. The discrete one differs from it in two ways. First, during a step the tip moves along straight lines in the computation, while the real links move it along arcs. We call the resulting error $\epsilon_n$. Second, the code updates the smoothed mouse before it looks at the tip, so it compares a new position with an old one.

**Proposition 16 (discrete error).** Let $e_n=s_n-z_n$ and $\theta'=\theta'(\theta_n,v_n,\hat\omega_n)$. On an undamped step,

$$
e_{n+1}=(1-h\lambda)e_n-\lambda h^2\nu_{n+1}-\epsilon_n,\qquad |\epsilon_n|\le\frac{h^2}{2}\sum_kr_k(\theta_k')^2 .
$$

*Proof.* From $|e^{ix}-1-ix|\le x^2/2$ for real $x$,

$$
z_{n+1}=\sum_kr_ke^{i\theta_k}e^{ih\theta_k'}=z_n+hJ\theta'+\epsilon_n,\qquad |\epsilon_n|\le\sum_kr_k\frac{(h\theta_k')^2}{2}.
$$

Here $J\theta'=v_n$, and since $s_{n+1}-z_n=e_n+h\nu_{n+1}$,

$$
v_n=\nu_{n+1}+\lambda(e_n+h\nu_{n+1})=(1+\lambda h)\nu_{n+1}+\lambda e_n .
$$

Therefore

$$
e_{n+1}=s_{n+1}-z_{n+1}=e_n+h\nu_{n+1}-hv_n-\epsilon_n=(1-h\lambda)e_n-\lambda h^2\nu_{n+1}-\epsilon_n .\qquad\blacksquare
$$

On the sliders $h\lambda\le30/240=1/8$, so $0<1-h\lambda<1$.

Two special cases show what this means on the screen: a mouse that does not move, and a mouse that moves in a straight line at constant velocity.

**Corollary 1 (still mouse).** If $\nu_n\to0$ and $\theta_n'\to0$, and all steps are undamped from some step on, then $e_n\to0$.

*Proof.* By Proposition 16, $|e_{n+1}|\le(1-h\lambda)|e_n|+a_n$ with $a_n=\lambda h^2|\nu_{n+1}|+|\epsilon_n|$. The bound on $\epsilon_n$ gives $a_n\to0$. Since $0<1-h\lambda<1$, it follows that $e_n\to0$. $\blacksquare$

So once the circles rest, the tip sits exactly on the mouse, even though $h$ is finite: links that do not turn make no arc error. Theorem 2 proves $\theta'\to0$ for the continuous law. For the discrete one we take it as an assumption here, which agrees with the runs of Section 9.

**Corollary 2 (constant mouse velocity $V$).** In the steady state $\nu=V$, and ignoring $\epsilon_n$:

- The first line of the step gives $\bar m_n-s_n=2V/\kappa$, so $\bar m_n-s_{n+1}=2V/\kappa-hV$.
- $e=(1-h\lambda)e-\lambda h^2V$ gives $e=-hV$: the tip is *ahead* of $s$ by one step of travel.
- Adding both,

$$
\bar m_n-z_{n+1}=\frac{2V}{\kappa}-2hV .
$$

The offset $-hV$ appears because $v_n$ compares the new $s_{n+1}$ with the old $z_n$. It is absent from Proposition 7 and vanishes as $h\to0$.

**Observed** ($N=20$, $q=0.1$).

| Quantity | Predicted | Measured |
|---|---|---|
| still mouse, tip error at rest | 0 | below $10^{-10}$ px |
| line at 500 px/s, $\lvert m-s\rvert$ | 197.9 px | 197.9 px |
| line at 500 px/s, tip ahead of $s$ | 2.1 px, ignoring $\epsilon_n$ | 2.0 px |
| line at 500 px/s, $\lvert m-z\rvert$ | 195.8 px, ignoring $\epsilon_n$ | 196.0 px |

**Algorithm (one step).**

```text
input: theta[1..N], s, nu, r, omega, mouse m, lambda, kappa, h
 1  mbar <- m, scaled down to length 0.98 R if it is longer
 2  nu   <- nu + h (kappa^2 (mbar - s) - 2 kappa nu)
 3  s    <- s + h nu
 4  z    <- sum of r_k (cos theta_k, sin theta_k)              loop over k
 5  v    <- nu + lambda (s - z)
 6  what <- omega |nu| / (|nu| + 200)                          loop over k
 7  accumulate a, b, c (entries of M), J what and |r|^2        loop over k
 8  mu   <- (a+c)/2 - hypot((a-c)/2, b);   tau <- 0.02 |r|^2
 9  if mu < tau:  d <- tau (1 - mu/tau)^2;   a <- a+d;   c <- c+d
10  eta  <- [[a,b],[b,c]]^(-1) (v - J what)                    2x2, closed form
11  theta_k <- theta_k + h (what_k + eta . u_k)                loop over k
```

Here `what` stands for $\hat\omega$. The always-turning version skips step 6 and uses `omega` itself.

**Cost.** Steps 1 (which sums the radii), 4, 6, 7 and 11 are single loops over $k$; the rest take constant time. So a step costs $O(N)$. The $N\times N$ matrix $P$ is never formed.

**Real time.** Each frame adds the elapsed time, at most 0.1 s, to an accumulator and runs as many whole steps as fit. The mouse is constant within a frame. Below 10 frames per second the simulation runs slower than real time.

## 11. Worked example

We now follow one evaluation of the control law by hand. Two circles are enough to see every step, and the numbers are chosen so that each circle controls exactly one direction. We ask the tip to move to the right at unit speed, with wanted speeds equal to zero.

Take $N=2$, $r=(2,1)$, $\theta=(0,\tfrac{\pi}{2})$, $\hat\omega=(0,0)$, $v=(1,0)$.

**Tip.** $z=2(1,0)+1(0,1)=(2,1)$.

**Jacobian.** $u_1=2(0,1)=(0,2)$ and $u_2=1(-1,0)=(-1,0)$, so

$$
J=\begin{pmatrix}0&-1\\ 2&0\end{pmatrix},\qquad
M=JJ^T=\begin{pmatrix}1&0\\ 0&4\end{pmatrix},\qquad \det M=4 .
$$

Proposition 10 agrees: $r_1^2r_2^2\sin^2(\tfrac\pi2)=4\cdot1\cdot1=4$.

**Damping.** $\mu=1$ and $\tau=0.02(4+1)=0.1$, so $\mu\ge\tau$ and $d=0$.

**Multiplier.** $J\hat\omega=0$, so $\eta=M^{-1}v=(1,0)$.

**Angular velocity.**

$$
\theta'=J^T\eta=\begin{pmatrix}0&2\\ -1&0\end{pmatrix}\begin{pmatrix}1\\ 0\end{pmatrix}=\begin{pmatrix}0\\ -1\end{pmatrix}.
$$

**Check.**

$$
J\theta'=\begin{pmatrix}0&-1\\ 2&0\end{pmatrix}\begin{pmatrix}0\\ -1\end{pmatrix}=\begin{pmatrix}1\\ 0\end{pmatrix}=v .
$$

In this pose, turning link 1 moves the tip only vertically and turning link 2 moves it only horizontally. The required velocity is horizontal, so link 2 does all the work. The solver's `angularVelocity` returns the same vector up to rounding (about $3\cdot10^{-17}$ in the first entry).

For $N=2$, $J$ is square and here invertible, so $J^+=J^{-1}$ and $P=0$. There is no internal motion for any $\hat\omega$. The slider starts at $N=5$.

## 12. Limitations

The method does what we asked of it, but with some costs and some open questions.

1. **Lag.** At constant mouse velocity $V$, smoothing gives a lag of $2|V|/\kappa$. Increasing $\lambda$ does not reduce it. Increasing $\kappa$ does, at the price of less smoothing.
2. **Damped poses.** Exact tracking is guaranteed only while $\mu\ge\tau$. **Observed:** for $N=5$ the tip error $|e|$ reached tens of pixels in some fast motions. It vanished once the mouse stopped.
3. **Singular rest.** Theorem 2 proves that the circles always stop, but it puts the tip on the mouse only if the chain stays away from singular poses. This was always so in the simulations, but it is not proved.
4. **Local rule.** The law is optimal at each instant and does not plan ahead. Nothing in it steers away from singular poses.
5. **Path dependence.** The same mouse position can correspond to different poses, depending on the history. This is known for redundant robot arms: even when the hand repeats a closed path, the joints need not return to where they started [5].
6. **Slow mouse.** The activity depends only on the speed. A mouse that moves very slowly gives very little natural turning, and the motion is then almost only the tracking part $J^+v$. The value $V_{1/2}=200$ px/s was chosen by eye.
7. **Changes of $r$.** The radii are constant during motion, but moving the $N$ or $q$ slider or resizing the window recomputes them, and the tip jumps. The chain then moves back to the mouse, even if the mouse is still.

## 13. Simulation setup

All **Observed** values come from `js/solver.js`, run unmodified in headless Chrome by temporary scripts that are not in the repository. In the main text `rest` is on, as in `still.html`. In Appendix A it is off, as in `index.html`.

- Window $1920\times1080$, so $C=1101.5$ px and $R=1321.7$ px.
- Unless stated otherwise, $\lambda=10$, $\kappa=5$, $\omega_0=0.3$ and $h=1/240$.
- The three moving paths are: a circle of radius 400 px at 2000 px/s; jumps between the corners of the window every 2 s; and the smooth curve $(600\sin1.3t,\ 330\cos1.9t)$ px.
- Runs on the moving paths last 60 s, and the straight line is followed for 3.6 s.
- The mouse is updated at every step, and errors are measured after the step.
- Initial angles are those of the page, except in half of the rest runs of Section 9 and in most of the freezing runs of Appendix A, which used random angles.
- The rest runs of Section 9 last 30 s (20 s for $N=60$).
- In Appendix A, still-mouse runs last 60 or 120 s, and errors are recorded after the first 5 s. A run counts as frozen if $\max_k|\theta_k'|<10^{-3}$ rad/s during the last 10 s of a 120 s run.

## 14. Related work

**The method.** The control law is a known one in robotics. Moving a hand through the pseudoinverse of the Jacobian goes back to Whitney [1]. Using the null space of a redundant arm for a secondary goal is usually credited to Liégeois [2], who used it to keep joints away from their limits. Damped least squares was introduced independently by Nakamura and Hanafusa [3] and by Wampler [4]. Buss [6] gives an accessible introduction to these methods for computer graphics.

**Similar animations.** Two families of web demos come close, each from one side:

- *Fourier epicycle demos* have the same look, but the user first draws a shape and the circles then replay it. Their radii come from the drawing, and the tip does not follow a live mouse.
- *Inverse kinematics demos* have chains of fixed-length segments that reach for the pointer, for example tentacles [7]. They often use FABRIK [8], a geometric method that moves the joints directly and does not use a Jacobian.

**What is specific to this project.** The combination: the secondary goal is a set of Fourier-like speeds, scaled by the speed of the mouse, so that a mouse-following arm looks like epicycles while it moves and rests when the mouse does. A short web search in December 2026 found no other project that does this. That is not proof that none exists.

## Appendix A. The always-turning version

In `index.html` the natural speeds always have full strength: $\zeta=1$ and $\hat\omega=\omega$. Everything up to Section 8 except Section 5.3, and Propositions 15 and 16, holds without change. Theorem 2 does not, and a new question takes its place: do the circles really turn forever?

### A.1 Motion with a still mouse

If the mouse is still, the pose is undamped and the transients have died out, then $s'=0$, $e=0$, $v=0$, and

$$
\theta'=P\omega .
$$

The tip stays fixed and the circles keep turning as long as $P\omega\ne0$.

Will this last forever? To find out, we look for a quantity that always moves in one direction. A good candidate is $\Phi=\omega_1\theta_1+\dots+\omega_N\theta_N$, which measures how far the circles have turned in their preferred directions. The next result shows that $\Phi$ never decreases, which leaves only two possible futures: either the circles make more and more turns, or they slowly come to rest.

The condition $\mu\ge\mu_0>0$ below says that the pose stays away from the bad poses of Section 8.

**Proposition A1 (still-mouse motion is a gradient ascent).** Let $\omega\ne0$ and $\Phi(\theta)=\omega^T\theta=\sum_k\omega_k\theta_k$. Along $\theta'=P\omega$,

$$
\frac{d\Phi}{dt}=\omega^TP\omega=\omega^TP^TP\omega=|P\omega|^2\ge0 .
$$

If the trajectory also stays in a region $\mu\ge\mu_0>0$, one of these holds:

1. $\Phi\to\infty$, and at least one circle turns through an unbounded angle; or
2. $\Phi$ stays bounded and $\theta'\to0$.

*Proof.* The derivative formula uses $P=P^T=P^2$. So $\Phi$ is nondecreasing, and it either diverges to $\infty$ or converges.

If $\Phi\to\infty$, then $|\theta|\ge\Phi/|\omega|\to\infty$, which is case 1.

If $\Phi$ converges, $f(t)=|P\omega|^2$ has a finite integral over $[0,\infty)$. As a function of the angles modulo $2\pi$, $P$ is smooth on the compact set $\mu\ge\mu_0$, so its derivatives are bounded there. Also $|\theta'|\le|\omega|$. So $f'$ is bounded and $f$ is uniformly continuous. A nonnegative, uniformly continuous, integrable function tends to 0, so $\theta'=P\omega\to0$. $\blacksquare$

The proposition does not say which case occurs. Perpetual motion is therefore **not** proved in general.

**Observed.** $N=20$, $q=0.1$, 40 mouse positions: in every run the circles were still turning during the last 10 s of 120 s. In one such run $\Phi$ was checked at every step after the first 5 s, and it never decreased.

### A.2 When does the motion stop?

So the circles either turn forever or come to rest. In this version a frozen picture is not what we want, so we need to know when the second case can happen. We proceed in the usual order: first find the equilibria, and then ask which of them attract the motion.

Let $m$ be constant with $|m|\le0.98R$, so $\bar m=m$. The state of the whole system consists of the smoothed mouse $s$, its velocity $s'$ and the pose $\theta$. The circles stop when $P\omega=0$, that is, when no part of the natural motion can be done without moving the tip. In terms of linear algebra, $\omega$ must then be a combination of the two rows of $J$. The set of these combinations is the *row space* of $J$, written $\mathrm{row}(J)$.

**Proposition A2.** Let $\mu\ge\tau$ (no damping).

1. At any instant, $\theta'=0$ iff $v=0$ and $\omega$ lies in the row space $\mathrm{row}(J)=\lbrace J^T\eta:\eta\in\mathbb{R}^2\rbrace$.
2. The state is an equilibrium iff $s=m$, $s'=0$, $z=m$ and $\omega\in\mathrm{row}(J)$.

*Proof.* By Proposition 9, $|\theta'|^2=|J^+v|^2+|P\omega|^2$, so $\theta'=0$ iff both terms vanish. $JJ^+=I$ makes $J^+$ injective, so $J^+v=0$ iff $v=0$. And $P\omega=0$ iff $\omega\in(\ker J)^\perp=\mathrm{row}(J)$. This proves 1.

For 2, $s$ is constant iff $s'=0$ and $0=s''=\kappa^2(m-s)$. Then $v=\lambda(m-z)$, which is zero iff $z=m$. Apply 1. $\blacksquare$

So the condition $\omega\in\mathrm{row}(J)$ stops the motion only once $v=0$. If $v\neq0$, the pose still moves with $\theta'=J^+v$.

**Damped equilibria.** The proposition assumes that there is no damping. With damping the circles can also stop, but then the tip does not rest on the mouse. Let $0<\mu<\tau$, so $J$ still has rank 2 and $J^T$ is injective. Put $\eta=-(M+dI)^{-1}(v-J\omega)$. Then

$$
\theta'=0\quad\Longleftrightarrow\quad\omega=J^T\eta .
$$

So $\omega\in\mathrm{row}(J)$ is still necessary. Insert $J\omega=M\eta$ into the definition of $\eta$ and solve for $v$:

$$
(M+dI)\eta=M\eta-v\quad\Longrightarrow\quad v=-d\eta .
$$

At equilibrium $s=m$ and $s'=0$, so $v=\lambda(m-z)$ and

$$
m-z=-\frac{d}{\lambda}\eta .
$$

For $\omega\neq0$ we have $\eta\ne0$, so a damped equilibrium stops *away* from the mouse.

### A.3 Finding the equilibria

The condition $\omega\in\mathrm{row}(J)$ is short, but it does not say where the mouse has to be. We can make it explicit. It means that $\omega=J^T\eta$ for some vector $\eta\in\mathbb{R}^2$. We describe $\eta$ by its length $\rho$ and its angle $\beta$. The condition then fixes the sine of each angle $\theta_k-\beta$. The cosine is known only up to a sign $\varepsilon_k=\pm1$, because two angles in each turn have the same sine.

So every equilibrium is described by $\rho$, $\beta$ and $N$ signs. The angle $\beta$ only rotates the whole picture. This gives a list that a computer can go through.

**Proposition A3 (explicit equilibria).** Let $\omega_0>0$. The undamped equilibrium poses are those poses with $\mu\ge\tau$ for which there are $\rho>0$, $\beta\in\mathbb{R}$ and signs $\varepsilon_k\in\lbrace-1,1\rbrace$ with $\rho\ge\max_k|\omega_k|/r_k$ and

$$
\sin(\theta_k-\beta)=-\frac{\omega_k}{\rho r_k},\qquad
\cos(\theta_k-\beta)=\varepsilon_k\sqrt{1-\frac{\omega_k^2}{\rho^2r_k^2}} .
$$

The corresponding mouse distance satisfies

$$
|m|^2=\left(\sum_k\varepsilon_k\sqrt{r_k^2-\frac{\omega_k^2}{\rho^2}}\right)^2+\frac{1}{\rho^2}\left(\sum_k\omega_k\right)^2 .
$$

*Proof.* By Proposition A2 we need $\omega=J^T\eta$ for some $\eta$. Write $\eta=\rho(\cos\beta,\sin\beta)$, with $\rho>0$ because $\omega\neq0$. Row $k$ is

$$
\omega_k=u_k^T\eta=\rho r_k(-\sin\theta_k\cos\beta+\cos\theta_k\sin\beta)=-\rho r_k\sin(\theta_k-\beta).
$$

This gives the sine, and the cosine follows up to sign. Then

$$
e^{-i\beta}z=\sum_kr_k\left[\cos(\theta_k-\beta)+i\sin(\theta_k-\beta)\right]=\sum_k\varepsilon_k\sqrt{r_k^2-\frac{\omega_k^2}{\rho^2}}-\frac{i}{\rho}\sum_k\omega_k .
$$

Take the squared modulus and use $z=m$. $\blacksquare$

Replacing $(\omega_0,\rho)$ by $(c\omega_0,c\rho)$ with $c>0$ changes nothing above. So for $\omega_0>0$ the undamped equilibrium poses do not depend on $\omega_0$. For $\omega_0=0$, $P\omega=0$, and every undamped pose with $z=m$ is an equilibrium.

### A.4 Which equilibria attract the motion?

Not every equilibrium is a danger. A ball can rest on top of a hill, but the smallest push makes it roll away. Only equilibria that pull nearby motions towards them can freeze the circles.

Our motion always goes uphill on $\Phi$ (Proposition A1), so it is attracted by the local *maxima* of $\Phi$. We look for them among the poses that keep the tip on the mouse, because with a still mouse the motion stays there. This set of poses is called the *fiber* of $m$. To recognize a maximum we use the second derivatives of $\Phi$ along the fiber. They turn out to be described by only $N$ numbers, $H_1,\dots,H_N$, one per circle.

**Proposition A4 (attracting equilibria).** At an undamped equilibrium, let $H_k=\rho r_k\cos(\theta_k-\beta)$ and let $H$ be the diagonal matrix with entries $H_1,\dots,H_N$. If $y^THy<0$ for all nonzero $y\in\ker J$, the equilibrium is asymptotically stable for the motion $\theta'=P\omega$ on the fiber $\lbrace\theta:z(\theta)=m\rbrace$. This condition requires at most two of the $H_k$ to be positive.

*Proof.* Near this pose $J$ has rank 2, so the fiber is a smooth manifold with tangent space $\ker J$. Let $\Lambda(\theta)=\omega^T\theta-\eta^Tz(\theta)$. On the fiber, $\Phi=\Lambda+\eta^Tm$, so $\Phi$ and $\Lambda$ differ by a constant. The full gradient of $\Lambda$ at the equilibrium is $\omega-J^T\eta=0$, so the second derivative of $\Phi$ along the fiber is the Hessian of $\Lambda$ restricted to $\ker J$. Because $z$ is a sum of functions of single angles, this Hessian is diagonal, with entries

$$
-\eta^T\frac{\partial^2z}{\partial\theta_k^2}=r_k\eta^T\begin{pmatrix}\cos\theta_k\\ \sin\theta_k\end{pmatrix}=\rho r_k\cos(\theta_k-\beta)=H_k .
$$

So $\Phi$ has a strict, nondegenerate local maximum on the fiber, and the equilibrium is isolated there. By Proposition A1, $\Phi$ increases strictly except at equilibria. So it is a strict Lyapunov function, i.e. a quantity that changes in one direction along every nearby motion and is extremal only at the equilibrium. By Lyapunov's theorem, the equilibrium is asymptotically stable: motions that start close to it stay close and converge to it.

If three $H_k$ were positive, $H$ would be positive definite on a 3-dimensional coordinate subspace. That subspace meets $\ker J$, which has codimension 2, in a nonzero vector: a contradiction. $\blacksquare$

Together, the last two propositions give a practical test: go through the list of equilibria and keep those that attract the motion and lie inside the window.

**Observed (freezing).** We scanned Proposition A3 numerically with the test of Proposition A4, for $5\le N\le20$ and all slider values of $q$. The scan looked for undamped attracting equilibria inside the window, i.e. with $|m|\le C\approx0.83R$. It found **none for $q\le0.2$**. For larger $q$ they appear, first near the corners:

| $N$ | smallest $q$ with an attracting equilibrium | smallest $\lvert m\rvert/R$ at $q=1$ |
|---|---|---|
| 5 | 0.25 | 0.60 |
| 6 | 0.30 | 0.56 |
| 8 | 0.40 | 0.62 |
| 10 | 0.45 | 0.66 |
| 12 | 0.50 | 0.68 |
| 16 | 0.55 | 0.71 |
| 20 | 0.60 | 0.73 |

So chains of nearly equal circles can freeze, and strongly decreasing ones do not seem to. The scan uses a finite grid in $\rho$, so it is evidence and not a proof.

Direct simulation agrees. None of 480 runs with $q\le0.2$ froze (several values of $N$ from 5 to 60). With $q=1$, runs froze for $N=5$ (13 of 50), $N=12$ (5 of 40) and $N=20$ (2 of 30), all with $|m|\ge0.6R$.

### A.5 Residual error of a still tip

In this version the circles still turn when the tip rests, so the arc error of Section 10 never disappears.

**Corollary A1.** If $\nu_n\to0$, and from some step on all steps are undamped with $\sum_kr_k(\theta_k')^2\le B$, then

$$
\limsup_{n\to\infty}|e_n|\le\frac{1}{h\lambda}\cdot\frac{h^2B}{2}=\frac{hB}{2\lambda}.
$$

*Proof.* Take norms in Proposition 16 and sum the geometric series with ratio $1-h\lambda$. $\blacksquare$

**Observed** ($N=20$, $q=0.1$, one mouse position, $B$ measured during the run).

| $h$ | bound $hB/(2\lambda)$ | largest error |
|---|---|---|
| 1/240 | 0.52 px | 0.24 px |
| 1/480 | 0.25 px | 0.12 px |
| 1/960 | 0.13 px | 0.06 px |

Over 40 mouse positions, the largest error was 0.27 px for $N=20$ and 1.4 px for $N=60$, where the natural speeds reach $30\omega_0$. In damped poses it can be larger: up to about 5 px for $N=5$ and $N=6$.

## References

1. D. E. Whitney, "Resolved motion rate control of manipulators and human prostheses", *IEEE Transactions on Man-Machine Systems* 10(2), 47–53, 1969.
2. A. Liégeois, "Automatic supervisory control of the configuration and behavior of multibody mechanisms", *IEEE Transactions on Systems, Man, and Cybernetics* 7(12), 868–871, 1977.
3. Y. Nakamura and H. Hanafusa, "Inverse kinematic solutions with singularity robustness for robot manipulator control", *Journal of Dynamic Systems, Measurement, and Control* 108, 163–171, 1986.
4. C. W. Wampler, "Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods", *IEEE Transactions on Systems, Man, and Cybernetics* 16(1), 93–101, 1986.
5. C. A. Klein and C. H. Huang, "Review of pseudoinverse control for use with kinematically redundant manipulators", *IEEE Transactions on Systems, Man, and Cybernetics*, 1983.
6. S. R. Buss, "Introduction to inverse kinematics with Jacobian transpose, pseudoinverse and damped least squares methods", 2004.
7. "Tentacles", Emergent Mind, <https://www.emergentmind.com/visualizations/tentacles>.
8. A. Aristidou and J. Lasenby, "FABRIK: a fast, iterative solver for the inverse kinematics problem", *Graphical Models*, 2011. <https://andreasaristidou.com/FABRIK>
