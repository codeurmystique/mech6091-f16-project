"""Author both LaTeX documents from fresh JSON evidence and explicit derivations."""
from pathlib import Path
import json, math
root=Path(__file__).resolve().parents[1]
def read(n):return json.loads((root/'results'/n).read_text())
d=read('design.json');v=read('model_verification.json');a=read('acceptance_checks.json')
sv=read('simulink_verification.json') if (root/'results/simulink_verification.json').exists() else {}
metrics={m['name']+('_linear' if m['linear'] else ''):m for m in a['metrics']}
n=metrics['step'];ci=metrics['circle'];re=metrics['rectangle'];unc=metrics['step_uncertain'];lg=metrics['step_large']
def num(x,digits=3):return f'{x:.{digits}f}' if x is not None else '--'
def sci(x):return f'{x:.2e}'
def matrix(rows):
    if not isinstance(rows[0],list):rows=[[x] for x in rows]
    def format_value(x):
        if abs(x)<1e-9:return '0'
        if abs(x)<1e-3:return f'{x:.9f}'.rstrip('0').rstrip('.')
        return f'{x:.6g}'
    return r'\begin{bmatrix}'+r' \\ '.join(' & '.join(format_value(x) for x in row) for row in rows)+r'\end{bmatrix}'
def figure(name,cap,label,width='.95'):
    return rf'\begin{{figure}}[htbp]\centering\includegraphics[width={width}\textwidth]{{../figures/{name}.png}}\caption{{{cap}}}\label{{{label}}}\end{{figure}}'
def table(headers,rows,widths=None):
    layout='l'+'r'*(len(headers)-1) if widths is None else widths
    return '\\begin{center}\\small\\begin{tabular}{'+layout+'}\\toprule\n'+' & '.join(headers)+r'\\\midrule'+'\n'+'\n'.join(' & '.join(str(x) for x in row)+r'\\' for row in rows)+'\n'+r'\bottomrule\end{tabular}\end{center}'
prefix=r'''\documentclass[11pt,a4paper]{article}
\usepackage[margin=24mm]{geometry}
\usepackage{amsmath,amssymb,bm,booktabs,longtable,array,graphicx,float,xcolor,listings,hyperref,fancyhdr}
\usepackage[T1]{fontenc}
\usepackage{lmodern}
\hypersetup{colorlinks=true,linkcolor=blue!45!black,urlcolor=blue!45!black,citecolor=blue!45!black}
\definecolor{navy}{RGB}{8,55,82}
\lstset{language=Matlab,basicstyle=\ttfamily\small,breaklines=true,frame=single,columns=fullflexible,keepspaces=true,commentstyle=\color{green!40!black},keywordstyle=\color{navy},showstringspaces=false}
\setlength{\parskip}{5pt}\setlength{\parindent}{0pt}
\setlength{\emergencystretch}{2em}
\pagestyle{fancy}\fancyhf{}\lhead{MECH 6091 -- F-16 autopilot}\rhead{Fall 2026}\cfoot{\thepage}
\setlength{\headheight}{14pt}
\newcommand{\dd}{\mathrm{d}}\newcommand{\sat}{\operatorname{sat}}\newcommand{\wrap}{\operatorname{wrap}}
\begin{document}
'''
report=prefix+r'''
\hypersetup{pageanchor=false}
\begin{titlepage}\centering
{\large Concordia University\\Gina Cody School of Engineering and Computer Science\\Department of Mechanical, Industrial and Aerospace Engineering\par}
\vspace{22mm}
{\Huge\bfseries F-16 Modelling and Autopilot Design\par}
\vspace{7mm}{\Large Nonlinear dynamics, linearization, integral state feedback and trajectory tracking\par}
\vspace{18mm}{\Large MECH 6091 -- Flight Control Systems\\Final Course Project, Fall 2026\par}
\vspace{15mm}{\large Pooria Saberi\\Laura\par}
\vspace{12mm}{\large Professor: Youmin Zhang\par}
\vfill
{\large Prepared: October 12, 2026\\Course submission deadline: December 10, 2026\par}
\vspace{8mm}\small Team names follow the user's supplied information. Student IDs, Laura's full name and the individual contribution declaration require team completion before submission.
\end{titlepage}
\hypersetup{pageanchor=true}\pagenumbering{roman}
\section*{Abstract}
This project develops an independent six-degree-of-freedom F-16 model from the Russell (2003) course aerodynamic tables, derives the longitudinal and lateral perturbation models, and implements a fixed linear-quadratic-integral (LQI) autopilot in both MATLAB and Simulink. Altitude and speed use a two-input longitudinal controller; bank uses a two-input lateral controller. Nonlinear guidance converts course and geometric path errors into bounded bank commands. Actuator lags, position limits, rate limits and anti-windup are part of the implementation.
The main operating point is 10,000 m altitude and 200 m/s speed. The base presentation's 300 m/s condition is retained as a comparison, but it is near Mach 1 in this atmosphere and the supplied coefficient tables have no Mach dependence. Thus 200 m/s is the more defensible main educational operating point. The leading-edge flap follows its quasi-steady schedule. The model retains coupling, asymmetric measured coefficients and nonzero lateral trim controls.
'''
report+=f"The independent implementation matches the original MEX plant over 100 perturbed states with a maximum derivative difference of {sci(v['raw_max_absolute'])}. The nonlinear 200 m altitude step has a 2\% settling time of {num(n['altitude_settling_s'],2)} s and {num(n['altitude_overshoot_percent'],2)}\% overshoot. Circular and rounded-rectangular paths have post-30-s RMS errors of {num(ci['path_rmse_m'],2)} m and {num(re['path_rmse_m'],2)} m, respectively. All reported values come from executed simulation files, not the base slides.\n"
report+=r'''
\section*{Evidence and authorship statement}
The 2026 outline controls the project scope. The supplied previous project is a reference for structure and control concepts, not evidence of this project's gains, simulation results, team membership or contribution. Original course files remain unchanged; new files live in a separate project folder. MATLAB R2022b executed the numerical experiments and the generated Simulink models. Raw data, controller matrices, deterministic seeds, logs and acceptance receipts accompany the report.
Codex assisted with the derivations, implementation, analysis and artifact preparation. The team must independently review the work, reproduce the demonstrations, and provide an accurate individual contribution declaration consistent with course policy. No human contribution has been invented. No aircraft hardware testing or certification is claimed.
\tableofcontents\newpage\pagenumbering{arabic}
\section{Requirements, scope and design decisions}
\subsection{Course requirements}
The outline asks for (a) nonlinear six-degree-of-freedom equations and a plane simplification; (b) an alternative MATLAB/Simulink model compared with the supplied model; (c) forces and moments with connected Simulink blocks and a superblock; (d) trim, stability derivatives and a linear model; (e) a linear controller with a linear plant; (f) that controller with the nonlinear plant; (g) conclusions; and (h) modifications for measurement errors and nonlinearities. Electronic code, report, PowerPoint slides and demonstrations complete the submission. The outline's project-selection email is due before October 29, 2026 at 5:30 pm. The planned presentation is December 10, 2026, 09:30--12:00, EV 12-163, with approximately 20 minutes per group. The team must handle these administrative actions; this package does not submit or email anything.
\subsection{Traceability}
\begin{longtable}{p{.12\textwidth}p{.36\textwidth}p{.43\textwidth}}\toprule
Item & Implementation & Fresh evidence\\\midrule\endhead
a & Newton--Euler derivation; longitudinal/lateral reduction & Inertia-energy invariant and independent model parity\\
b & Independent MATLAB interpolation and dynamics; nonlinear Simulink model & 100-state derivative parity and short open-loop comparison; Simulink time-domain comparison\\
c & Aerodynamic, thrust and gravity loads; six named load blocks in a nonlinear superblock & Editable \texttt{F16\_Nonlinear\_Autopilot.slx} and successful simulation\\
d & Scaled six-variable trim; central finite differences; native linear State-Space block & Trim residual and half-step derivative convergence\\
e & Fixed LQI gains with actuator-augmented linear plant & \texttt{step\_linear.mat} and linear Simulink test\\
f & Same gains with nonlinear plant & Step, circle, rectangle, noise, uncertainty and large-command experiments\\
g & Performance and validity discussion & Metrics tables and plotted raw traces\\
h & Seeded sampled measurement noise, low-pass filtering, anti-windup and bank limiting & Noise/jitter comparison and simultaneous model-uncertainty test\\
Submission & LaTeX/PDF report and guide, code/models, PowerPoint and MP4 demos & Deliverables listed in the reproduction section\\\bottomrule
\end{longtable}
\subsection{Relationship to the base presentation}
Bai, Cui and Wang's 33-slide project motivates longitudinal augmentation, altitude/speed loops, lateral LQI and measurement-state estimation. It gives 10,000 m and 300 m/s, with an angle of attack of 2.9915 deg and an elevator of -2.1068 deg. It uses throttle/power notation, whereas Russell's plant accepts thrust in pounds-force. Its printed gains and flying-quality claims cannot be transferred without matching the model, units, trim, actuator and state conventions. Here every gain is redesigned and every result recomputed. The primary design differs by using an actuator-augmented LQI in both planes and explicit course/path guidance.
The base document provides ideas and examples; the 2026 outline supplies the requirements. The numerical tolerances used below are this project's declared targets. They do not replace course requirements or establish compliance with the military flying-quality criteria mentioned in the base slides. Constant velocity is interpreted as a constant true-airspeed command, with transient speed errors measured and reported. A sharp geometric rectangle is replaced by tangent circular corners so that a fixed-wing aircraft can fly the reference with finite bank and turn rate.
The path bank requirement is checked before simulation. A mathematical rectangle has discontinuous tangent at its corners, which a finite-speed aircraft cannot follow exactly. The chosen rectangle has circular corner fillets; this interpretation is visible in every plot and metric.
\section{Conventions and nonlinear rigid-body model}
\subsection{Frames, states and units}
Body $x_b$ points forward, $y_b$ right and $z_b$ down. A flat, nonrotating Earth and fixed local navigation frame are assumed; nominal mass and inertia are constant and wind is zero. Navigation uses north $N$, east $E$ and altitude $h$ positive upward. Euler angles use the 3-2-1 sequence: roll $\phi$, pitch $\theta$, yaw $\psi$. The aircraft state and actuator input are
\begin{align}
x&=[N,E,h,\phi,\theta,\psi,V_T,\alpha,\beta,p,q,r]^T,\\
u&=[T,\delta_e,\delta_a,\delta_r]^T.
\end{align}
Internal units match the course model: distances ft, speed ft/s, mass slugs, forces lbf and moments lbf-ft. States and body rates use rad and rad/s. Control-surface arguments use degrees. Inertia uses slug-ft$^2$. Reported paths, altitude and speed use SI. Conversion occurs once at configuration and once at reporting:
\[
h_{\rm ft}=h_{\rm m}/0.3048,\quad V_{\rm ft/s}=V_{\rm m/s}/0.3048,\quad
\delta_{\rm deg}=180\delta_{\rm rad}/\pi.
\]
Angles of attack and sideslip enter the lookup tables in degrees, even though they remain radians in the state vector. Confusing these conventions produces large errors without necessarily causing a software exception.
The source constants are $g=32.17$ ft/s$^2$, $m=636.94$ slugs, $S=300$ ft$^2$, $b=30$ ft, $\bar c=11.32$ ft, $x_{cg}=0.30\bar c$, $x_{cg,r}=0.35\bar c$, and
\[
J=\begin{bmatrix}9496&0&-982\\0&55814&0\\-982&0&63100\end{bmatrix}.
\]
The negative off-diagonal entry in $J$ is essential: the supplied $J_{xz}=982$ is a product-of-inertia convention, not a positive matrix entry. The source sets engine gyroscopic momentum to zero; this model does the same.
\subsection{Velocity parametrization}
The body velocities are
\[
\bm v_b=[U,V_b,W]^T=V_T[\cos\alpha\cos\beta,\ \sin\beta,\ \sin\alpha\cos\beta]^T.
\]
$V_b$ denotes lateral body velocity and is distinct from total speed $V_T$. With $\bm\omega=[p,q,r]^T$, Newton's law in a rotating body frame is
\begin{equation}\dot{\bm v}_b=\frac{\bm F_b}{m}-\bm\omega\times\bm v_b.\label{eq:trans}\end{equation}
Thus
\begin{align}
\dot U&=rV_b-qW+X/m,\\
\dot V_b&=pW-rU+Y/m,\\
\dot W&=qU-pV_b+Z/m.
\end{align}
Here $[X,Y,Z]^T$ includes aerodynamic force, thrust and body-frame gravity. The corresponding speed/angle derivatives follow by differentiating the velocity parametrization:
\begin{align}
\dot V_T&=(U\dot U+V_b\dot V_b+W\dot W)/V_T,\\
\dot\alpha&=(U\dot W-W\dot U)/(U^2+W^2),\\
\dot\beta&=(\dot V_b V_T-V_b\dot V_T)/(V_T^2\cos\beta).
\end{align}
These formulas retain geometric nonlinearities. The code rejects low-speed or near-vertical Euler singularities instead of silently returning invalid dynamics.
\subsection{Rotation and navigation}
Angular momentum gives
\begin{equation}J\dot{\bm\omega}=\bm M_b-\bm\omega\times J\bm\omega.\label{eq:rotation}\end{equation}
The independent implementation solves this matrix equation directly. With no applied moment, $\dd(\bm\omega^TJ\bm\omega/2)/\dd t=0$; the acceptance test checks this identity independently of the course component formulas.
Let $c_\eta=\cos\eta$, $s_\eta=\sin\eta$. The body-to-NED rotation is
\[
R_b^n=\begin{bmatrix}
c_\theta c_\psi&s_\phi s_\theta c_\psi-c_\phi s_\psi&c_\phi s_\theta c_\psi+s_\phi s_\psi\\
c_\theta s_\psi&s_\phi s_\theta s_\psi+c_\phi c_\psi&c_\phi s_\theta s_\psi-s_\phi c_\psi\\
-s_\theta&s_\phi c_\theta&c_\phi c_\theta
\end{bmatrix}.
\]
Navigation obeys $[\dot N,\dot E,-\dot h]^T=R_b^n\bm v_b$. Attitude kinematics are
\[
\begin{bmatrix}\dot\phi\\\dot\theta\\\dot\psi\end{bmatrix}
=\begin{bmatrix}1&s_\phi\tan\theta&c_\phi\tan\theta\\0&c_\phi&-s_\phi\\0&s_\phi/c_\theta&c_\phi/c_\theta\end{bmatrix}\bm\omega.
\]
Ground-track course is $\chi=\operatorname{atan2}(\dot E,\dot N)$. It differs from yaw when sideslip or bank is present; guidance and reported course errors use $\chi$, not an approximation $\chi=\psi$.
\subsection{Plane simplifications}
For ideal symmetric longitudinal motion set $\phi=\beta=p=r=0$, maintain a fixed heading, and use $x_{lon}=[h,V_T,\alpha,\theta,q]^T$. Then $\dot\theta=q$, $\dot h=V_T\sin(\theta-\alpha)$ and $\dot q=M/J_y$. Body forces reduce to
\[
\dot U=-qW-g\sin\theta+(X_a+T)/m,\qquad
\dot W=qU+g\cos\theta+Z_a/m.
\]
For local lateral motion about nearly level flight, hold $h,V_T,\alpha,\theta$ at trim and use $x_{lat}=[\beta,\phi,p,r]^T$. Approximate $\dot\phi=p+r\tan\theta_0$, $\dot\psi=r/\cos\theta_0$, and linearize the lateral force and rolling/yawing moments. These are design reductions, not assumptions imposed on the nonlinear validation plant. The measured high-fidelity tables are slightly asymmetric, so trim sideslip and lateral controls need not vanish. The complete Jacobian retains all cross-coupling; extracting the two design submatrices is an approximation whose adequacy is evaluated with the full nonlinear model.
\section{F-16 forces, moments and aerodynamic data}
\subsection{Force assembly and atmosphere}
\begin{align}
\bm F_a&=\bar qS[C_X,C_Y,C_Z]^T,\qquad \bm F_T=[T,0,0]^T,\\
\bm F_g&=mg[-\sin\theta,\cos\theta\sin\phi,\cos\theta\cos\phi]^T,\\
\bm M_a&=\bar q S[bC_l,\bar c C_m,bC_n]^T,\qquad
\bm F_b=\bm F_a+\bm F_T+\bm F_g.
\end{align}
The exact course atmosphere is retained: $f_T=1-0.703\times10^{-5}h_{ft}$, $\rho=0.002377 f_T^{4.14}$, $T_R=519f_T$ below 35,000 ft and $T_R=390$ above; $\bar q=\rho V_T^2/2$, $p_s=1715\rho T_R$, and $M=V_T/\sqrt{1.4(1716.3)T_R}$. This empirical atmosphere is an educational approximation, not a full standard-atmosphere implementation.
\subsection{Coefficient equations}
Use $d_a=\delta_a/21.5$, $d_r=\delta_r/30$, $d_f=1-\delta_{LEF}/25$. Base coefficients and increments depend on tabulated $\alpha_{deg},\beta_{deg}$ and, where applicable, $\delta_e$. The six total coefficients are
\begin{align}
C_X={}&C_{X0}+\Delta C_{Xf}d_f+\frac{\bar c q}{2V_T}(C_{Xq}+\Delta C_{Xqf}d_f),\\
C_Z={}&C_{Z0}+\Delta C_{Zf}d_f+\frac{\bar c q}{2V_T}(C_{Zq}+\Delta C_{Zqf}d_f),\label{eq:cz}\\
C_m={}&C_{m0}\eta_e+C_Z(x_{cg,r}-x_{cg})+\Delta C_{mf}d_f
+\frac{\bar c q}{2V_T}(C_{mq}+\Delta C_{mqf}d_f)+\Delta C_m,\\
C_Y={}&C_{Y0}+\Delta C_{Yf}d_f+(\Delta C_{Ya}+\Delta C_{Yaf}d_f)d_a+\Delta C_{Yr30}d_r\nonumber\\
&+\frac{b}{2V_T}[(C_{Yr}+\Delta C_{Yrf}d_f)r+(C_{Yp}+\Delta C_{Ypf}d_f)p],\\
C_n={}&C_{n0}+\Delta C_{nf}d_f-C_Y(x_{cg,r}-x_{cg})\bar c/b
+(\Delta C_{na}+\Delta C_{naf}d_f)d_a+\Delta C_{nr30}d_r\nonumber\\
&+\frac{b}{2V_T}[(C_{nr}+\Delta C_{nrf}d_f)r+(C_{np}+\Delta C_{npf}d_f)p]+\Delta C_{n\beta}\beta_{deg},\\
C_l={}&C_{l0}+\Delta C_{lf}d_f+(\Delta C_{la}+\Delta C_{laf}d_f)d_a+\Delta C_{lr30}d_r\nonumber\\
&+\frac{b}{2V_T}[(C_{lr}+\Delta C_{lrf}d_f)r+(C_{lp}+\Delta C_{lpf}d_f)p]+\Delta C_{l\beta}\beta_{deg}.
\end{align}
For example $\Delta C_{Xf}=C_{X,LEF}(\alpha,\beta)-C_{X0}(\alpha,\beta,0)$ and $\Delta C_{na}=C_{n,a20}(\alpha,\beta)-C_{n0}(\alpha,\beta,0)$. Combined aileron/LEF increments subtract both the LEF baseline and the corresponding aileron increment. These subtractions matter: directly adding a deflected-control table double-counts the baseline.
The deep-stall increment is zero in the supplied model and remains zero here. Although several grids extend to high angle of attack, this project validates only the low-angle cruise manoeuvres actually simulated.
\subsection{Independent interpolation and the correction}
The supplied C interpolation stores $\alpha$ fastest, then $\beta$, then elevator. MATLAB's column-major \texttt{reshape} matches that ordering. Forty-three lookup functions use cached \texttt{griddedInterpolant} objects with linear interpolation and no extrapolation. Out-of-grid queries stop the simulation. Absolute file paths remove dependence on the working directory for the independent implementation.
In \texttt{nlplant.c}, the $C_Z$ pitch-rate multiplier uses \texttt{delta\_Cz\_lef} instead of the separately loaded \texttt{delta\_Czq\_lef}. Equation~\ref{eq:cz} uses the rate increment. A legacy switch reproduces the original term exactly for parity testing. The main model uses the corrected term. Because a C compiler is not selected on this host, the existing original MEX binary remains untouched. A transparent wrapper applies the mathematically equivalent correction to its output derivatives:
\begin{align}
\Delta C_Z&=\frac{\bar c q}{2V_T}(\Delta C_{Zqf}-\Delta C_{Zf})d_f,\\
\Delta\dot W&=\bar qS\Delta C_Z/m,\quad
\Delta\dot V_T=W\Delta\dot W/V_T,\\
\Delta\dot\alpha&=U\Delta\dot W/(U^2+W^2),\quad
\Delta\dot\beta=-V_b\Delta\dot V_T/(V_T^2\cos\beta),\\
\Delta\dot q&=\bar qS\bar c(x_{cg,r}-x_{cg})\Delta C_Z/J_y.
\end{align}
The correction is zero at the steady trim where $q=0$; it changes pitch dynamics, not the trim value. The corrected independent MATLAB implementation and corrected MEX wrapper agree over the same perturbed states. Other legacy issues, including low-fidelity rudder handling, are outside the selected high-fidelity path and are not silently fixed.
\subsection{Leading-edge flap and actuators}
The LEF schedule used here is the steady part of the original filter:
\[
\delta_{LEF}=\sat_{[0,25]}(1.38\alpha_{deg}-9.05\bar q/p_s+1.45).
\]
The original dynamic angle-of-attack filter $(2s+7.25)/(s+7.25)$ and its 0.136 s actuator do not appear in this reduced implementation. This is an explicit model change. The model comparison uses the same imposed LEF value in both implementations; it does not establish equivalence to the complete legacy \texttt{F16Block.mdl} with dynamic LEF. Adding LEF states and relinearizing is a concrete extension when faster or high-alpha manoeuvres are required.
Each of the four controlled actuators obeys
\[
\dot a_i=\sat_{[-\dot a_{max,i},\dot a_{max,i}]}
\big((\sat_{[a_{min,i},a_{max,i}]}(u_{c,i})-a_i)/\tau_i\big),
\]
with outward motion blocked at a position boundary. The limits are
'''
report+=table(['Actuator',r'$\tau$ (s)','Position bounds','Rate bound'],[['Thrust','1.000','1000 to 19000 lbf','10000 lbf/s'],['Elevator','0.0495','-25 to +25 deg','60 deg/s'],['Aileron','0.0495','-21.5 to +21.5 deg','80 deg/s'],['Rudder','0.0495','-30 to +30 deg','120 deg/s']], 'lccc')
report+=r'''
The aircraft block uses actual actuator positions, not their commands. Integral feedback also measures these states. Rate limits act inside the differential equations, rather than clipping plots after integration.
\section{Trim and linearized models}
\subsection{Steady flight as a moving equilibrium}
Steady level flight is not a stationary position equilibrium: $\dot N=V_{T0}$ while altitude, attitude, speed, aerodynamic angles and body rates remain constant. Requiring $\dot N=0$ would make a cruising trim impossible. Set $\phi_0=p_0=q_0=r_0=0$, $\theta_0=\alpha_0$, and $\psi_0=-\beta_0$ to align the inertial velocity with north. Optimize $(\alpha_0,\beta_0,\delta_{e0},T_0,\delta_{a0},\delta_{r0})$ so $(\dot V_T,\dot\alpha,\dot\beta,\dot p,\dot q,\dot r)=0$. Scaling separates large thrust units from small angular quantities. Bounded least squares prevents infeasible trim controls; an independent residual assertion checks all stationary derivatives including $\dot h$.
'''
x=d['x0'];u=d['u0']
report+=table(['Quantity','Value','Unit'],[['Altitude',num(x[2]*.3048,1),'m'],['True airspeed',num(x[6]*.3048,1),'m/s'],['Mach',num(d['atmos'][0],4),'--'],[r'$\alpha_0=\theta_0$',num(math.degrees(x[7]),6),'deg'],[r'$\beta_0$',num(math.degrees(x[8]),6),'deg'],[r'$\psi_0$',num(math.degrees(x[5]),6),'deg'],['Thrust',num(u[0],4),'lbf'],['Elevator',num(u[1],6),'deg'],['Aileron',num(u[2],6),'deg'],['Rudder',num(u[3],6),'deg'],['LEF',num(d['lef'],6),'deg']], 'lrl')
report+=f"The largest stationary trim derivative is {sci(max(abs(q) for q in v['trim']['residual']))}. This is numerical equilibrium within the selected model; it is not a measured aircraft trim.\n"
report+=r'''
\subsection{Stability derivatives}
For $\delta x=x-\bar x(t)$ and $\delta u=u-u_0$, first-order expansion gives
\[
\delta\dot x=A\delta x+B\delta u,\qquad A_{ij}=\left.\frac{\partial f_i}{\partial x_j}\right|_0,
\quad B_{ij}=\left.\frac{\partial f_i}{\partial u_j}\right|_0.
\]
Central differences use $A_{:,j}=[f(x_0+h_je_j,u_0)-f(x_0-h_je_j,u_0)]/(2h_j)$ and analogous input differences. Position steps are 1 ft, altitude 0.1 ft, speed 0.01 ft/s, angular/rate steps $10^{-5}$ in their native units, thrust 1 lbf and surfaces $10^{-3}$ deg. A second calculation halves every step. This convergence test checks finite-difference sensitivity without assuming one step size is correct. Symmetric differences at table knots measure a local averaged derivative; the piecewise-linear aerodynamic interpolation is not globally smooth.
'''
report+=f"Relative Frobenius differences on step halving are {sci(v['jacobian']['Arelative'])} for $A$ and {sci(v['jacobian']['Brelative'])} for $B$. The full $12\\times12$ and $12\\times4$ matrices are retained in \\texttt{{design.mat}}.\n"
report+=r'\subsection{Longitudinal and lateral matrices}'+'\n'
report+=r'The longitudinal order is $[\delta h,\delta V_T,\delta\alpha,\delta\theta,\delta q]$, with inputs $[\delta T,\delta\delta_e]$.'+'\n'
report+=r'\[A_{lon}='+matrix(d['Alon'])+r',\]'+'\n'+r'\[B_{lon}='+matrix(d['Blon'])+r'.\]'+'\n'
report+=r'The lateral order is $[\delta\beta,\delta\phi,\delta p,\delta r]$, with inputs $[\delta\delta_a,\delta\delta_r]$.'+'\n'
report+=r'\[A_{lat}='+matrix(d['Alat'])+r'.\]'+'\n'+r'\[B_{lat}='+matrix(d['Blat'])+r'.\]'+'\n'
report+=r'''
These are dimensional derivatives in the stated units: the elevator columns are per degree, not per radian. Entries below $10^{-9}$ in magnitude are displayed as zero; full precision remains in the saved matrices. The altitude kinematic terms are large because speed is in ft/s. A matrix entry cannot be interpreted safely without its row and column unit.
\section{Autopilot design}
\subsection{Actuator augmentation and integral action}
For either plane let $x_p$ be the selected aircraft states, $a_p$ the actuator perturbations and $u_c$ the command perturbations. With $D_\tau=\operatorname{diag}(1/\tau_i)$,
\[
\dot\xi=A_f\xi+B_fu_c,\quad\xi=\begin{bmatrix}x_p\\a_p\end{bmatrix},\quad
A_f=\begin{bmatrix}A_p&B_p\\0&-D_\tau\end{bmatrix},\quad B_f=\begin{bmatrix}0\\D_\tau\end{bmatrix}.
\]
Tracked outputs are $[h,V_T]^T$ in the longitudinal plane and $\phi$ in the lateral plane. Define $z=\int(r-C_f\xi)\dd t$, so
\[
\begin{bmatrix}\dot\xi\\\dot z\end{bmatrix}=
\underbrace{\begin{bmatrix}A_f&0\\-C_f&0\end{bmatrix}}_{A_a}
\begin{bmatrix}\xi\\z\end{bmatrix}+\underbrace{\begin{bmatrix}B_f\\0\end{bmatrix}}_{B_a}u_c+
\begin{bmatrix}0\\I\end{bmatrix}r.
\]
The infinite-horizon cost is $J=\int_0^\infty(\xi_a^TQ\xi_a+u_c^TRu_c)\dd t$. Solve
\[
A_a^TP+PA_a-PB_aR^{-1}B_a^TP+Q=0,\qquad K=R^{-1}B_a^TP,
\]
and command $u=u_0-K_x\xi-K_iz$. The sign of $z$ is reference minus measurement; changing that convention without changing $K_i$ makes the loop incorrect. Full-state measurement follows the outline. Integral action handles constant tracking errors within available control authority; it cannot guarantee zero error under persistent saturation or infeasible references.
\subsection{Weights and numerical gains}
The design uses scaled penalties $Q_{jj}=1/s_j^2$, $R_{ii}=1/u_{scale,i}^2$. Longitudinal scales in state order $[h,V_T,\alpha,\theta,q,T,\delta_e,z_h,z_V]$ are $[400,30,0.05,0.05,0.15,2000,5,1500,150]$ in their corresponding internal units. Lateral scales in order $[\beta,\phi,p,r,\delta_a,\delta_r,z_\phi]$ are $[0.03,0.15,0.3,0.3,8,8,0.5]$. Input scales are $[2000,5]$ longitudinal and $[8,8]$ lateral. These are design tradeoffs, not actuator limits or course-imposed tolerances.
'''
report+=r'The longitudinal gain is partitioned as $K_{lon}=[K_{x,lon}\ K_{i,lon}]$:'+'\n'
report+=r'\[K_{x,lon}='+matrix([row[:7] for row in d['Klon']])+r',\]'+'\n'+r'\[K_{i,lon}='+matrix([row[7:] for row in d['Klon']])+r'.\]'+'\n'+r'\[K_{lat}='+matrix(d['Klat'])+r'.\]'+'\n'
report+=f"The augmented controllability ranks are {d['lonRank']} of 9 and {d['latRank']} of 7. All continuous design poles have negative real parts. The exact sampled-data calculation, including zero-order-held actuator commands, the full coupled Jacobian, the local course loop and Euler integration of the controller errors, has spectral radius {num(a['sampled_spectral_radius'],8)} at 50 Hz. North/east position integrators are excluded from this stability calculation because the controller follows a course rather than regulating fixed position in the step experiment.\n"
report+=r'Controllability uses PBH rank tests at every augmented open-loop eigenvalue after state/input scaling. Direct powers of the unscaled longitudinal controllability matrix return numerical rank 8 because of conditioning across feet, radians, thrust and fast actuator poles. The scaled PBH test confirms rank 9; this analysis correction leaves the numerical gains exactly unchanged.'+'\n'
report+=figure('poles','Aircraft and augmented LQI design poles. Pole locations describe local stability, not global nonlinear guarantees.','fig:poles')
report+=r'''
\subsection{Guidance and realizable references}
The inner controller remains linear and fixed. Nonlinear guidance generates a bank reference:
\[
\phi_c=\sat_{\pm35^\circ}\left[\arctan(V_0^2\kappa/g)+
\arctan\left(\frac{V_0}{g\tau_\chi}\wrap(\chi_d-\chi)\right)\right],\quad\tau_\chi=8\, \mathrm{s}.
\]
The first term is coordinated-turn curvature feedforward; the second corrects course error. Wrapped differences use $\operatorname{atan2}(\sin e,\cos e)$. The relation $\dot\chi\approx g\tan\phi/V_T$ motivates the feedforward, but the nonlinear aircraft simulation computes course from its actual velocity.
The altitude step is +200 m at 5 s. Course steps +10 deg at 30 s while speed remains 200 m/s. The circle starts at the origin heading north, with centre $(N_c,E_c)=(0,R)$ and $R=10$ km. For radial angle $\zeta$ and $e_R=\rho-R$, guidance uses $\chi_d=\zeta+\pi/2+\arctan(4e_R/R)$ and $\kappa=1/R$. A positive radial error steers inward. The rectangle uses an outer side dimension of 30 km, four 10 km straight sections and four 10 km-radius quarter-circle fillets. Analytic nearest-point projection onto the eight segments produces cross-track error $e_\perp$; $\chi_d=\chi_{tangent}-\arctan(e_\perp/(V_0\tau_\chi))$. Straight curvature is zero and corner curvature is $1/R$. Position and tangent are continuous, while curvature changes at joins; the actuator dynamics absorb the resulting bank-command transitions.
'''
report+=f"The circle's coordinated-turn demand is {num(a['circle_required_bank_deg'],2)} deg. The 35 deg bank limit implies a minimum steady coordinated radius of {num((200**2)/(32.17*.3048*math.tan(math.radians(35)))/1000,2)} km. The chosen 10 km radius satisfies this check. One circle lap takes {num(2*math.pi*10000/200,2)} s; one rounded-rectangle lap takes {num(4*(10000+math.pi*10000/2)/200,2)} s. The 360 s and 580 s tests cover more than one lap.\n"
report+=r'''
\subsection{Anti-windup and measurement filtering}
Let $u_{raw}$ be the unconstrained command and $u_{sat}$ its position-limited value. Define $K_i=\operatorname{blkdiag}(K_{i,lon},K_{i,lat})$. Back calculation uses
\[
\dot z=(r-y)-0.5K_i^\dagger(u_{sat}-u_{raw}).
\]
Because the command contains $-K_i z$, this sign drives the integral contribution towards an available command. The pseudoinverse distributes the two lateral actuator residuals to one bank integrator. This implementation acts on position saturation; it does not explicitly compensate rate saturation. A normalized actuator-residual map and rate-aware conditioning are reasonable extensions for aggressive manoeuvres.
Noise experiments add independent Gaussian samples at controller ticks, not at arbitrary ODE evaluations. The standard deviations are 2 ft for north/east, 1 ft altitude, 0.05 deg roll/pitch, 0.10 deg yaw/alpha/beta, 0.5 ft/s speed and 0.10 deg/s body rates. Seed 6091 repeats the same noise sequence for the raw and filtered cases. The first-order measurement filter is
\[
\hat x_k=\hat x_{k-1}+\lambda(x_{meas,k}-\hat x_{k-1}),\quad
\lambda=T_s/(0.08+T_s),\quad T_s=0.02\, \mathrm{s}.
\]
Euler-angle increments are wrapped before filtering. This is a low-pass filter, not a Kalman observer; it trades measurement-noise suppression for delay. A future LQG or extended-Kalman estimator should include actuator states, sensor covariance and process-model uncertainty, and should be verified on the nonlinear plant rather than asserted to improve performance automatically.
\section{Implementation and verification method}
\subsection{MATLAB implementation}
\texttt{setup\_project} computes trim, the Jacobian and gains. \texttt{f16\_aero} independently assembles table-based forces and moments. \texttt{f16\_rigidbody} evaluates the matrix Newton--Euler equations. \texttt{f16\_rhs} selects either this implementation or the corrected original MEX wrapper. \texttt{f16\_simulate} updates the controller at 50 Hz, holds each command over a sample interval, and integrates the aircraft/actuator states with RK4. Controller integrators use forward Euler. Guidance is reevaluated at controller ticks. Every result saves raw states, actual controls, commanded controls and references.
\subsection{Simulink models}
\texttt{F16\_Nonlinear\_Autopilot.slx} exposes aerodynamic interpolation, axial/side/normal forces, roll/pitch/yaw moments, thrust, gravity and Newton--Euler dynamics inside a nonlinear superblock. The six load branches are named signal blocks; the coefficient tables compute their values. Aircraft and actuator Integrator blocks close the loop through a 50 Hz Level-2 MATLAB S-function controller. The functions execute interpreted MATLAB and target simulation; no real-time code-generation readiness is claimed.
\begin{figure}[htbp]\centering\includegraphics[width=.98\textwidth]{../figures/simulink_force_superblock.png}\caption{The actual delivered nonlinear force/moment superblock. Six explicit load branches join thrust, gravity and the independently derived Newton--Euler dynamics.}\end{figure}
\texttt{F16\_Linear\_Autopilot.slx} uses a native State-Space block on perturbations. An explicit clock term adds the moving north-position equilibrium. The actual input subtracts $u_0$ and the output adds $x_0$ plus the trim translation. \texttt{F16\_Russell\_Comparison.slx} uses the original course MEX core with the explicit correction wrapper and the same autopilot. The four actual actuator states feed back in every model. Initialization uses portable absolute paths and an existing design file; it does not silently redesign the controller at model opening.
The authoring host completed the five comparison runs in headless MATLAB mode (\texttt{-nojvm}); ordinary desktop-mode attempts encountered native heap corruption. Short and full headless runs provide the execution evidence. The mode changes the desktop environment, not the model equations or solver.
\subsection{Comparison and numerical verification}
The parity test perturbs altitude, attitude, speed, aerodynamic angles, rates and all four controls over 100 seeded states. With the legacy rate term, the independent implementation agrees with the untouched original MEX. With the corrected term, it agrees with the corrected wrapper. A 2 s open-loop perturbed-elevator integration checks cumulative agreement. Finite-difference half steps check derivative convergence. A torque-free rotational-energy identity and rounded-path join/closure checks provide independent invariants. A second RK4 integration with two substeps per controller tick preserves the 50 Hz controller and isolates the plant integration error; changing the controller sample rate would conflate two effects.
'''
report+=table(['Check','Observed result'],[['Original-plant derivative parity',sci(v['raw_max_absolute'])],['Corrected-plant derivative parity',sci(v['corrected_max_absolute'])],['2 s open-loop state difference',sci(v['open_loop_2s_state_difference'])],['RK4 refinement altitude difference (m)',sci(v['refinement_max_altitude_m'])],['RK4 refinement speed difference (m/s)',sci(v['refinement_max_speed_ms'])],['RK4 refinement bank difference (deg)',sci(v['refinement_max_bank_deg'])]],'lr')
report+=r'\subsection{Executed Simulink comparisons}'+'\n'
rows=[]
for key,value in sv.items():
    rows.append([key.replace('F16_','').replace('_',' '),sci(value['altitude_max_difference_m']),sci(value['speed_max_difference_ms']),sci(value['bank_max_difference_deg'])])
report+=table(['Simulink model/test',r'$\max|\Delta h|$ (m)',r'$\max|\Delta V|$ (m/s)',r'$\max|\Delta\phi|$ (deg)'],rows,'lrrr')
report+=r'Comparisons align both simulations on the 50 Hz controller grid. Simulink integrates with RK4 at 0.01 s, while the main MATLAB run uses a 0.02 s plant step. Small residual differences therefore include integration and logging alignment. The comparison must pass the tolerances in the verification code before it counts as confirmed evidence.'+'\n'
pure=read('pure_lqi_verification.json')
report+=r'\subsection{Direct linear-controller comparison for outline items e and f}'+'\n'
report+=r'To isolate the linear inner controller from nonlinear guidance, a separate experiment prescribes +200 m altitude at 5 s and +5 deg bank at 30 s, with constant 200 m/s speed and the outer course/path guidance disabled. The same LQI gains run on linear and nonlinear plants in MATLAB and Simulink. No position command saturates, so the controller feedback law remains the fixed affine LQI law. These direct tests address outline items e and f, while the earlier course/path tests evaluate the complete guidance/autopilot system.'+'\n'
report+=table(['Plant','Final altitude error (m)','Final bank error (deg)','Simulink altitude difference (m)'],[[kind.capitalize(),sci(pure[kind]['final_altitude_error_m']),sci(pure[kind]['final_bank_error_deg']),sci(pure[kind]['simulink_altitude_max_difference_m'])] for kind in ['linear','nonlinear']],'lrrr')
report+=r'''\section{Results and analysis}
\subsection{Acceptance criteria and test matrix}
The outline does not prescribe numerical performance bounds. This project defines demonstrable engineering targets: nominal 200 m-step settling below 60 s, overshoot below 10\%, final altitude error below 1 m, final speed error below 0.1 m/s and final course error below 0.2 deg; circle RMS path error below 100 m and rounded-rectangle RMS below 200 m after the first 30 s; bank below 35.1 deg including numerical tolerance; actuator position/rate constraints; and recovery below 5 m altitude and 1 m/s speed in the selected uncertainty and larger-step tests. These are project acceptance criteria, not certification requirements.
'''
rows=[]
labels={'step_linear':'Linear step','step':'Nonlinear step','circle':'Circle','rectangle':'Rounded rectangle','step_noise':'Noisy step','step_filtered':'Filtered noisy step','step_uncertain':'Uncertain plant','step_large':'Large step'}
for key,m in metrics.items(): rows.append([labels[key],str(int(m['duration'])),num(m['altitude_rmse_m'],2),num(m['speed_rmse_ms'],3),num(m['path_rmse_m'],2) if key in ['circle','rectangle'] else '--'])
report+=table(['Experiment','Duration (s)','Altitude RMS (m)','Speed RMS (m/s)','Path RMS (m)'],rows,'lrrrr')
report+=r'Altitude RMS includes commanded step transients; it is not steady-state error. Circle error is radial error and rectangle error is signed cross-track error to the nearest geometric segment. Path metrics exclude the first 30 s; full traces remain available. No path metric is reported for the course-step experiment because it does not define a geometric route.'+'\n'
report+=figure('step_comparison','Same fixed controller on linear and nonlinear plants, plus nonlinear course tracking.','fig:step')
report+=f"The nonlinear altitude step settles in {num(n['altitude_settling_s'],2)} s with {num(n['altitude_overshoot_percent'],2)}\% overshoot. Final altitude and speed errors at 120 s are {sci(n['final_altitude_error_m'])} m and {sci(n['final_speed_error_ms'])} m/s. Maximum speed deviation during the complete manoeuvre is {num(n['max_speed_error_ms'],3)} m/s; the controller therefore regulates approximately constant speed rather than imposing an algebraically exact speed constraint. The final course error is {num(n['final_heading_error_deg'],4)} deg. Small differences from the linear response reflect the real coupling and aerodynamic/geometric nonlinearities.\n"
report+=r'\subsection{Actuator feasibility}'+'\n'+figure('actuators','Actual actuator positions and commands in the nominal nonlinear step test.','fig:actuators')
rows=[]
for key in ['step','circle','rectangle','step_large']:
 m=metrics[key];rows.append([labels[key],num(m['max_surface_deg'][0],2),num(m['max_surface_deg'][1],2),num(m['max_surface_deg'][2],2),num(100*m['command_saturation_fraction'],2)])
report+=table(['Experiment','Elevator max (deg)','Aileron max (deg)','Rudder max (deg)','Saturation (\%)'],rows,'lrrrr')
report+=r'Surface values above are maxima of absolute actual deflection; saturation is the fraction of controller samples where any position command reaches a bound. Actual rate maxima are recorded in each metrics file and checked against the model limits. Successful tracking with small surface commands is consistent with low-angle cruise manoeuvres, not evidence of aggressive-flight capability.'+'\n'
report+=r'\subsection{Circular and rectangular paths}'+'\n'+figure('circle_tracking','Nonlinear circular-path tracking with 10 km radius at 200 m/s.','fig:circle')+figure('rectangle_tracking','Rounded rectangle with outer side 30 km and 10 km corner radius.','fig:rectangle')
report+=f"After the initial 30 s, the circle has {num(ci['path_rmse_m'],2)} m RMS and {num(ci['path_max_m'],2)} m maximum radial error. The rectangle has {num(re['path_rmse_m'],2)} m RMS and {num(re['path_max_m'],2)} m maximum cross-track error. The rectangular corner transitions produce larger errors because curvature changes abruptly, while the circular curvature is constant. Their maximum banks are {num(ci['max_bank_deg'],2)} deg and {num(re['max_bank_deg'],2)} deg. Altitude RMS errors are {num(ci['altitude_rmse_m'],2)} m and {num(re['altitude_rmse_m'],2)} m.\n"
report+=r'\subsection{Measurement noise}'+'\n'+figure('noise_comparison','Seeded raw and filtered measurement noise. The lower panel zooms into steady flight to reveal command jitter.','fig:noise')
report+=f"For samples from 60 s onward, the standard deviation of successive elevator command changes drops from {num(a['raw_elevator_command_jitter_deg'],4)} deg to {num(a['filtered_elevator_command_jitter_deg'],4)} deg with the filter. This metric quantifies command jitter; it is not a sensor-error estimate. The same seed supports a controlled comparison. One realization demonstrates the proposed noise treatment but does not estimate worst-case probability or statistical reliability. The filter may change transient response because its delay appears inside feedback.\n"
report+=r'\subsection{Nonlinearities and uncertainty}'+'\n'+figure('uncertainty','Simultaneous +10\% mass and -10\% aerodynamic force/moment scaling with unchanged gains and nominal initial trim.','fig:uncertainty')
report+=f"The uncertainty test keeps the nominal controller and initial state, increases mass by 10\%, and scales aerodynamic forces and moments down by 10\%. Inertia remains unchanged, so this is a deliberate parameter stress test rather than a geometrically consistent redesign of an aircraft. Final altitude and speed errors are {num(unc['final_altitude_error_m'],3)} m and {num(unc['final_speed_error_ms'],3)} m/s. The larger-command test uses +1000 m altitude and +30 deg course, with final errors {num(lg['final_altitude_error_m'],3)} m and {num(lg['final_speed_error_ms'],3)} m/s at 180 s. These finite cases demonstrate recovery only for the tested changes; they do not prove robust stability over an entire uncertainty set.\n"
report+=r'''\section{Conclusions and limitations}
The project meets the modelling and control requirements for the selected educational F-16 model: independent nonlinear dynamics, force/moment assembly, verified trim, dimensional stability derivatives, fixed LQI autopilots, matched linear/nonlinear tests, nonlinear trajectory guidance, noise treatment and an executed Simulink implementation. The report's performance claims link to raw files and fresh checks. Integral state feedback supports accurate final tracking while actuator and guidance limits preserve realizable commands.
The most significant model limitations are the quasi-steady LEF assumption, no Mach-dependent aerodynamic correction, an approximate atmosphere, no engine spool/power model beyond a first-order thrust actuator, fixed inertia and mass, no wind/gust field, Euler singularities and validation at one operating point. The 300 m/s base comparison is near Mach 1 and must not be interpreted as validated transonic F-16 physics. The main subsonic operating point avoids that especially problematic interpretation, but even it remains a simulation of the supplied educational data.
The inner controller is linear; the complete path-following system also includes nonlinear guidance, saturation, rate limiting and optional filtering. Local poles and sampled-data eigenvalues do not establish global stability of those nonlinear combinations. The noise test uses one realization and the uncertainty test one simultaneous parameter perturbation. Hardware feasibility, certification, flying-quality compliance and real-flight performance remain outside this evidence.
For improvement, add dynamic LEF and engine states, retune or schedule gains over a tested altitude/speed grid, implement rate-aware anti-windup, use a covariance-based state estimator, smooth curvature transitions with clothoids, and test wind disturbances plus multiple noise/parameter seeds. Each improvement requires new trim/linearization or nonlinear validation, not merely a claim that it will work.
\section{Reproduction, deliverables and contribution declaration}
\subsection{Files and commands}
Open the package's \texttt{matlab} folder in MATLAB and run
\begin{lstlisting}
addpath(pwd)
run_project('numerical')   % trim, gains, all MATLAB runs and acceptance checks
run_project('simulink')    % build .slx models and execute comparisons
run_project('media')       % regenerate plots and two MP4 demonstrations
run_project('verify')      % fresh model/step and saved-data consistency checks
% Or: run_project('all')
\end{lstlisting}
Required products are MATLAB, Control System Toolbox, Optimization Toolbox and Simulink; the existing legacy binary is Windows x64. The independent MATLAB backend works without a MEX compiler. For another platform, compile the preserved original C source or select the independent backend and adjust the parity workflow. A selected C compiler was unavailable on the authoring host, so no rebuilt-binary claim is made. Interpreted Level-2 S-functions are for normal simulation mode.
The report/guide LaTeX sources live in \texttt{report}; generated figures live in \texttt{figures}; raw MAT/CSV/JSON files in \texttt{results}; execution evidence in \texttt{evidence}; the editable PowerPoint deck in \texttt{presentation}; and two 20 s MP4 demonstrations in \texttt{demo}. Compile each document with Tectonic from the \texttt{report} directory, or use a standard LaTeX installation that supports the listed packages. \texttt{tools/write\_report.py} regenerates numerical text from fresh JSON receipts before compilation. TeX source, figures and PDFs travel together in the ZIP package.
For a shorter check of an extracted package, \texttt{run\_project('verify')} recomputes trim, the Jacobian and gains, repeats the 100-state core comparison, repeats the complete 120 s nominal nonlinear step, and recomputes metrics from all ten saved MATLAB trajectories. It does not repeat the full Simulink runs. The latter are reproduced by \texttt{run\_simulink\_checks(false)} using the delivered models, followed by \texttt{run\_pure\_lqi\_tests}. The verification receipts distinguish fresh simulations from consistency checks on saved data.
\subsection{Presentation and demonstration}
The supplied PowerPoint deck targets approximately 20 minutes and includes speaker notes with source references and suggested timing. Show both trajectory MP4s after the tracking results. The videos accelerate simulation time and magnify a generic aircraft marker; they visualize the recorded trajectory, not an aircraft geometry/flight-test reconstruction. Their 3D views use a separate altitude scale to show metre-level variations against kilometre horizontal distances; vertical variation is visually magnified. A live demonstration can open the generated nonlinear Simulink model, select \texttt{c.name='circle'} or \texttt{'rectangle'}, set the stop time to 360 or 580 s and run with the saved design. Preserve the original gains for a fair comparison.
\subsection{Individual contribution declaration}
\begin{tabular}{p{.21\textwidth}p{.69\textwidth}}\toprule
Team member & Contribution to be confirmed by the team\\\midrule
Pooria Saberi & Not supplied. Add the actual derivation, code, testing, analysis and presentation responsibilities performed.\\
Laura & Full name, student ID and contribution not supplied. Add the actual work performed.\\\bottomrule
\end{tabular}
Student IDs: not provided. These fields are intentionally explicit; the package cannot truthfully invent them. The team must verify institutional requirements for acknowledging software and AI assistance.
\appendix
\section{Controller implementation and file map}
\begin{longtable}{p{.36\textwidth}p{.54\textwidth}}\toprule
File & Purpose\\\midrule\endhead
\texttt{f16\_config.m} & Units, flight condition, aircraft constants, actuator limits and experiment parameters\\
\texttt{f16\_table.m}, \texttt{data/*.dat} & Cached independent aerodynamic interpolation; original table values\\
\texttt{f16\_aero.m} & Six coefficients and dimensional loads, plus exact legacy compatibility switch\\
\texttt{f16\_rigidbody.m}, \texttt{f16\_rhs.m} & Nonlinear Newton--Euler plant and corrected MEX alternative\\
\texttt{f16\_trim.m}, \texttt{f16\_linearize.m} & Bounded trim and central-difference stability derivatives\\
\texttt{f16\_design.m}, \texttt{f16\_control.m} & Augmented LQI design, fixed feedback and anti-windup\\
\texttt{f16\_course.m}, \texttt{f16\_reference.m} & Ground course, step/circle/rectangle guidance\\
\texttt{f16\_rect\_path.m}, \texttt{f16\_rect\_guidance.m} & Geometric reference and nearest-point projection\\
\texttt{f16\_simulate.m}, \texttt{f16\_actuator.m} & Sampled controller, held commands, RK4 and actuator dynamics\\
\texttt{sf\_f16\_term.m}, \texttt{sf\_f16\_autopilot.m} & Force/dynamics and sampled-controller Simulink blocks\\
\texttt{build\_simulink\_models.m} & Editable nonlinear, linear and original-core comparison models\\
\texttt{verify\_models.m}, \texttt{f16\_validate.m} & Parity, independent invariants and acceptance checks\\
\texttt{verify\_delivery.m} & Recompute the design, repeat a nominal nonlinear step, and verify saved metrics against raw data\\
\texttt{run\_experiments.m}, \texttt{run\_simulink\_checks.m} & Reproducible numerical and Simulink evidence\\
\texttt{f16\_metrics.m}, \texttt{export\_result.m} & Defined performance metrics and raw data exports\\
\texttt{f16\_plot\_results.m}, \texttt{f16\_demo.m} & Evidence figures and video demonstrations\\\bottomrule
\end{longtable}
\section{Recorded continuous design poles}
'''
for name,key in [('Longitudinal','lonPoles'),('Lateral','latPoles')]:
    report+=table([name+' pole real part (1/s)','Imaginary part (rad/s)'],[[num(row[0],6),num(row[1],6)] for row in d[key]],'rr')
report+=r'''\section{Representative executable implementation}
The following listings are the delivered source files. All additional functions remain in the code folder and should be inspected with these listings when tracing the complete implementation.
\lstinputlisting[caption={Independent Newton--Euler dynamics}]{../matlab/f16_rigidbody.m}
\lstinputlisting[caption={Actuator-augmented LQI design}]{../matlab/f16_design.m}
\lstinputlisting[caption={Fixed feedback and integral anti-windup}]{../matlab/f16_control.m}
\lstinputlisting[caption={Reference and path guidance}]{../matlab/f16_reference.m}
\clearpage
\begin{thebibliography}{9}
\bibitem{outline} Y. Zhang, \emph{MECH 6091 -- Flight Control Systems: Outline for Final Course Project}, Concordia University, Fall 2026, issued September 4, 2026. Supplied two-page PDF.
\bibitem{base} J. Bai, Y. Cui and X. Wang, \emph{Mech 6091 -- Flight Control System Course Project}. Supplied 33-slide PDF, date not stated.
\bibitem{russell} R. S. Russell, \emph{Non-linear F-16 Simulation using Simulink and Matlab}, University of Minnesota, version 1.0, June 22, 2003. Supplied \texttt{F16Manual.pdf}, C/MATLAB source and aerodynamic tables.
\bibitem{nasa} L. T. Nguyen et al., \emph{Simulator Study of Stall/Post-Stall Characteristics of a Fighter Airplane with Relaxed Longitudinal Static Stability}, NASA TP-1538, December 1979. \url{https://ntrs.nasa.gov/citations/19800005879}. The NASA catalogue confirms the report identity and provenance; the implemented equations and tabular data are those shipped in the course package.
\bibitem{lqr} MathWorks, \emph{lqr: Linear-Quadratic Regulator design}, official documentation. \url{https://www.mathworks.com/help/control/ref/lti.lqr.html}. Syntax and actual execution checked on R2022b; the online page describes a newer release.
\bibitem{sfunction} MathWorks, \emph{Write Level-2 MATLAB S-Functions}, official documentation. \url{https://www.mathworks.com/help/simulink/sfg/writing-level-2-matlab-s-functions.html}. Implementation verified on R2022b.
\end{thebibliography}
\end{document}
'''
if len(sv)==5:
    (root/'report/Final_Project_Report.tex').write_text(report,encoding='utf-8')
guide=prefix+r'''
\title{F-16 Project Implementation Guide\\\large Step-by-step reproduction and understanding}
\author{Pooria Saberi and Laura\\MECH 6091 -- Fall 2026}
\date{October 12, 2026}\maketitle
\section{What this guide enables}
This guide walks from the supplied course tables to the independently derived model, fixed controller, executed Simulink models and final evidence. The companion final report contains the derivation and measured analysis. Treat the delivered configuration and design matrices as a consistent set; changing units, trim, state order or LEF assumptions requires regenerating them.
\section{Step 1: open the project and check products}
Start MATLAB R2022b or a compatible release. Open the package's \texttt{matlab} directory as the current folder. The main numerical workflow needs MATLAB, Control System Toolbox and Optimization Toolbox. The model workflow additionally needs Simulink. The existing course MEX file is Windows x64. Run:
\begin{lstlisting}
addpath(pwd)
ver
c = f16_config();
disp([c.h0 c.V0]) % internal ft and ft/s, not SI
\end{lstlisting}
The original course folder remains unchanged. All new work is contained in \texttt{F16\_Course\_Project}. The independent model reads its \texttt{data} folder using absolute paths. The MEX opens tables relative to its working folder; the experiment and comparison functions temporarily enter \texttt{legacy} and restore the previous folder afterwards.
To check the delivered package before regenerating its results, run \texttt{run\_project('verify')}. This recomputes the design and a complete 120 s nonlinear step and checks ten saved trajectories against their recorded metrics. To replace all numerical results with new simulations, use the \texttt{numerical} stage in Step 6. Keep the 200 m/s speed in the main configuration; the base slides' 300 m/s example uses a different design condition and cannot share these gains.
\section{Step 2: understand and verify the nonlinear plant}
The state is $[N,E,h,\phi,\theta,\psi,V_T,\alpha,\beta,p,q,r]^T$. Forces use body axes forward/right/down, while altitude is positive up. \texttt{f16\_aero} returns aerodynamic force and moment. \texttt{f16\_rhs} adds thrust and gravity. \texttt{f16\_rigidbody} computes translation, attitude, navigation and angular acceleration.
Control-surface values use degrees; attitudes/rates use radians. The independent table interpolator must preserve alpha-fastest ordering. The LEF schedule is quasi-steady, and the selected high-fidelity rate term corrects the documented source mismatch. First inspect the complete report's modelling conventions and correction before experimenting with gains.
\begin{lstlisting}
[c,d] = setup_project();
dx = f16_rhs(d.x0,d.u0,c);
disp(dx') % first entry is steady north velocity, not zero
e = verify_models(d,c);
\end{lstlisting}
\texttt{verify\_models} compares 100 perturbed states against the unchanged binary and then checks the corrected wrapper. It also integrates a short perturbed-elevator test. These comparisons establish equivalence of the cores at an imposed LEF; they do not reproduce all dynamics of the old \texttt{F16Block.mdl}.
\section{Step 3: compute trim without forcing position to stop}
Level cruise is a moving equilibrium. Set $\phi,p,q,r=0$ and optimize alpha, beta, elevator, thrust, aileron and rudder. Measured tables have small asymmetries, so fixing the lateral controls to zero leaves nonzero lateral accelerations. \texttt{f16\_trim} uses bounded, scaled least squares and verifies the final stationary derivatives.
\begin{lstlisting}
[x0,u0,info] = f16_trim(c);
disp(rad2deg(x0(4:6)))
disp(rad2deg(x0(8:9)))
disp(u0)
disp(info.residual)
\end{lstlisting}
'''
guide+=f"For the delivered primary condition, alpha is {num(math.degrees(x[7]),6)} deg, elevator {num(u[1],6)} deg and thrust {num(u[0],3)} lbf. Actual values should match within solver tolerance. If trim fails, check units and table bounds before adjusting controller gains.\n"
guide+=r'''
\section{Step 4: linearize and interpret each derivative}
\begin{lstlisting}
[A,B,check] = f16_linearize(x0,u0,c);
lon = [3 7 8 5 11]; % h, V, alpha, theta, q
lat = [9 4 10 12];  % beta, phi, p, r
Alon=A(lon,lon); Blon=B(lon,1:2);
Alat=A(lat,lat); Blat=B(lat,3:4);
disp(check)
\end{lstlisting}
An $A$ entry describes the sensitivity of one derivative to one state perturbation. A $B$ entry describes sensitivity to an actuator perturbation. Surface columns are per degree. Half-step convergence verifies numerical differentiation locally. Because the aerodynamic interpolator is piecewise linear, derivative interpretation at a knot needs care.
The reduced plane models select submatrices; the full plant still contains the omitted coupling. Keep the full matrices for verification and the linear Simulink plant. A reference step uses perturbation dynamics plus a moving trim trajectory; adding only the fixed initial position incorrectly removes normal cruise translation.
\section{Step 5: design the same controller for both plants}
\begin{lstlisting}
d = f16_design(A,B,x0,u0,c);
disp(d.Klon); disp(d.Klat)
disp(d.lonPoles); disp(d.latPoles)
\end{lstlisting}
Include actuator states before adding output-error integrators. Set $\dot z=r-y$, form the augmented $(A_a,B_a)$, choose dimensional scaled penalties and call \texttt{lqr}. Partition gains into state/actuator and integral parts. The longitudinal augmented dimension is 9; the lateral dimension is 7. The controller command adds the trim input and then applies actual position limits. Rate limits belong in the actuator dynamics.
Do not retune gains separately for the nonlinear comparison. The delivered experiments use the same numerical gains in every primary case. The outer course/path loop produces bank reference, while altitude and speed references remain independent.
\section{Step 6: run the primary experiments}
\begin{lstlisting}
run_project('numerical')
% Outputs: design.mat/json, eight result MAT/CSV sets,
% per-test metrics, model_verification.json, acceptance_checks.json
\end{lstlisting}
The command tests the linear and nonlinear +200 m altitude/+10 deg course steps, a 10 km-radius circle, a rounded 30 km rectangle, raw and filtered noise, simultaneous +10\% mass/-10\% aerodynamic scaling, and +1000 m/+30 deg commands. Circle and rectangle test durations cover more than one lap. All runs initialize from the same nominal trim. The uncertainty test deliberately starts away from its own equilibrium to reveal recovery behaviour.
\texttt{f16\_validate} checks independent rotation/path invariants, sample-data stability, actuator limits, the low-angle envelope and performance criteria. The refinement test halves the plant integration step while preserving the controller's 50 Hz sampling. An assertion failure is a meaningful failure to investigate, not a request to suppress the test.
\section{Step 7: build and inspect the Simulink implementation}
\begin{lstlisting}
run_project('simulink')
open_system('F16_Nonlinear_Autopilot.slx')
\end{lstlisting}
The nonlinear superblock contains six named force/moment branches, thrust and gravity, and a Newton--Euler block. Actual actuator Integrator states connect both to the plant and to the controller. The controller maintains integrals and optional filtered measurements in DWork states, updated at exactly 0.02 s. The linear model uses a native State-Space block. The comparison model uses the course nonlinear MEX with the correction wrapper.
The files are genuine editable Simulink models, generated by \texttt{build\_simulink\_models}. If MATLAB/Simulink complains about starting its local connector/web service inside a restricted execution environment, run MATLAB in a permitted local environment. On the authoring host, unrestricted local execution and explicit library initialization allowed successful model creation. The ordinary desktop-mode nonlinear run encountered native heap corruption; all five full comparisons succeeded with Java disabled. After building the models, this tested headless command can be run from a terminal whose current folder is \texttt{matlab}:
\begin{lstlisting}
matlab -nojvm -batch "addpath(pwd); run_simulink_checks(false); run_pure_lqi_tests"
\end{lstlisting}
Headless mode changes desktop initialization rather than equations or the integration scheme. Plots and videos were exported in a separate normal MATLAB session. A subsequent explicit sample-mode declaration resolved a normal S-function compilation error during implementation.
For a manual trajectory run:
\begin{lstlisting}
load('../results/design.mat','c','d')
c.name='circle'; c.backend='matlab';
sim('F16_Nonlinear_Autopilot','StopTime','360');
% Rectangle: c.name='rectangle'; StopTime='580'.
\end{lstlisting}
To use the MEX comparison model manually, change to \texttt{legacy} first (after adding the parent MATLAB directory), because the original binary opens table files by relative name.
\section{Step 8: compare results before explaining them}
\begin{lstlisting}
s=load('../results/step.mat');
plot(s.r.t,s.r.x(:,3)*.3048)
xlabel('Time (s)'); ylabel('Altitude (m)'); grid on
disp(s.m)
run_project('media')
\end{lstlisting}
Steady-state error is the final difference from command. RMS altitude error includes the initial commanded transient. Settling time uses a 2\% band on the step size and checks that the remainder of the trace stays inside. Circle path error is radial; rectangle path error is signed cross-track to the nearest segment. Both published path RMS metrics exclude the first 30 s. Actuator command jitter uses the standard deviation of successive elevator command changes from 60 s onward. Keep these definitions with the plots so the reader can compare like quantities.
\section{Step 9: understand noise and nonlinear improvements}
Noise samples occur at controller ticks with seed 6091. Resampling noise inside RK4 calls would make the realization depend on the ODE solver. The 80 ms low-pass filter reduces command jitter, but its phase lag can affect response. Integral action, back-calculation, bank limits and rate-limited actuators address only specific nonlinear effects. They do not create a global stability guarantee.
For further work, implement dynamic LEF, engine states, scheduled gains, rate-aware anti-windup, covariance-based estimation, smoother corner curvature, and multi-seed disturbances. Rerun trim, derivatives and nonlinear acceptance tests after changing the plant or controller. A single passing simulation at one flight condition is insufficient evidence for an entire flight envelope.
\section{Step 10: prepare the report, slides and demonstration}
Compile \texttt{Final\_Project\_Report.tex} and this guide from their \texttt{report} directory. All graphics and source listings use relative paths inside the portable package. The presentation includes suggested timing and references in speaker notes. The two MP4 files each show 20 s of accelerated, recorded flight trajectory with a generic magnified marker and telemetry. The 3D view uses a separate altitude scale to reveal metre-level variations against kilometre horizontal distances. Include both in the course submission as the outline requests.
Complete Laura's full name, student IDs and the individual contribution declaration. Review and rehearse the derivations, source correction, unit conversion and main validity limits. Confirm the project-selection email and the final Moodle/email submission separately. This package does not perform those administrative actions.
\clearpage\section{Quick diagnosis}
\begin{longtable}{p{.32\textwidth}p{.58\textwidth}}\toprule
Symptom & Check first\\\midrule\endhead
Wrong trim or unrealistic forces & Feet versus metres, radians versus degrees, correct high-fidelity table order\\
Trim residual in lateral channels & Free beta, aileron and rudder; measured tables are asymmetric\\
Unstable integral loop & $z=r-y$ sign and gain partition/order; actual actuator feedback\\
Huge circular error & Required bank $\arctan(V^2/(gR))$ versus the bank limit\\
Discontinuous rectangle & Fillet joins and nearest-point projection; no instantaneous 90 deg aircraft turn\\
Different noise run with a new solver & Noise sampling only on controller ticks, deterministic seed\\
MEX cannot find tables & Working folder \texttt{legacy}; independent model uses absolute data paths\\
Out-of-grid error & Aerodynamic angle/elevator validity; do not replace with silent extrapolation\\
Simulink cannot load or start local service & Run in a permitted local MATLAB environment; inspect saved diagnostic logs\\
Report has old numbers & Regenerate numerical evidence and report source from JSON before compiling\\\bottomrule
\end{longtable}
\end{document}
'''
(root/'report/Implementation_Guide.tex').write_text(guide,encoding='utf-8')
print('Authored implementation guide from fresh measured evidence. Final report authored only when all five Simulink receipts exist.')
