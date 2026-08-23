clc, clear, close all;
%%
%[text] ## Quadcopter model - Linear model
%[text] $\\frac{dx}{dt} = f(x,u)$ 
%%
%[text] ## Linear acceleration
% Coordinates and variables
syms phi theta psi  % euler angles
syms u1             % Control
syms m g            % Constants

% Total Thrust
To = [0; 0; u1] %[output:276c7c91]
% Gravity acceleration
G = [0;0;-g];
% Rotational matrix
R = [cos(psi)*cos(theta),  cos(psi)*sin(theta)*sin(phi)-sin(psi)*cos(phi),  cos(psi)*sin(theta)*cos(phi)+sin(psi)*sin(phi); %[output:group:7d0bfd02] %[output:316212f1]
    sin(psi)*cos(theta),  sin(psi)*sin(theta)*sin(phi)+cos(psi)*cos(phi),  sin(psi)*sin(theta)*cos(phi)-cos(psi)*sin(phi); %[output:316212f1]
    -sin(theta),                cos(theta)*sin(phi),                                            cos(theta)*cos(phi)] %[output:group:7d0bfd02] %[output:316212f1]
% Linear acceleration

%[text] $\\text{Linear Acceleration} = \[\\ddot{x},\\ddot{y},\\ddot{z}\]^\\top $
LinearAccel = (1/m)*R*To + G %[output:5238622f]
var_nonlinear = [sin(phi),sin(theta),sin(psi),cos(phi),cos(theta),cos(psi)];
var_linear = [phi,theta,psi,1,1,1];
sys_linearized = subs(LinearAccel,var_nonlinear,var_linear) %[output:6ce87ca7]
A1 = subs(jacobian(sys_linearized,[phi, theta, psi]),[phi, theta, psi],[0, 0, 0]);
% At steady-state U1 = m*g
A1 = subs(A1,u1/m,g) %[output:4d998ba5]
B1 = subs(jacobian(sys_linearized,u1),[phi, theta, psi],[0, 0, 0]) %[output:4502c4ff]
%%
%[text] ## Angular acceleration
% Coordinates and variables
syms Ixx Iyy Izz  % inertial moments
syms p q r        % velocity body variables
syms u2 u3 u4       % Control
syms L k_drag        % Constants

Inertial = diag([Ixx, Iyy, Izz]) %[output:6e50ecf2]
% Rotational matrix
S = [1, sin(phi)*tan(theta), cos(phi)*tan(theta); %[output:group:48ceb9cf] %[output:903d9ffb]
    0, cos(phi),               -sin(phi); %[output:903d9ffb]
    0, sin(phi)/cos(theta), cos(phi)/cos(theta)] %[output:group:48ceb9cf] %[output:903d9ffb]
var_nonlinear = [sin(phi),sin(theta),sin(psi),cos(phi),cos(theta),cos(psi),tan(phi),tan(theta),tan(psi)];
var_linear = [phi,theta,psi,1,1,1,phi,theta,psi];
S = subs(S,var_nonlinear,var_linear) %[output:1d56dcac]
% Centripetal force
centripetalForce = cross([p;q;r],Inertial*[p;q;r]) %[output:0d2a95eb]
MB = [1/L; 1/L; 1/k_drag].*[u2; u3; u4] %[output:2d48081e]
AngularAccel = (Inertial^-1)*(MB - centripetalForce);
AngularAccel = simplify(AngularAccel) %[output:934bbd14]
A2 = jacobian(AngularAccel,[p, q, r]) %[output:92d320fc]
A2 = subs(A2,[p, q, r],zeros(1,3)) %[output:000d61fb]
B2 = jacobian(AngularAccel,[u2, u3, u4]) %[output:46e0d62d]
%%
%[text] ## State Space system modeling
%[text] $\\dot{x}(t) = A\_{nxn}x(t)+B\_{nxm}u(t)$
%[text] $x(t) = \[x,y,z,\\phi,\\theta,\\psi,\\dot{x},\\dot{y},\\dot{z},p,q,r\]^\\top$
%[text] $u(t) = \[u\_1,u\_2,u\_3,u\_4\]^\\top$
%[text] $u\_1=\\sum\_{j}F\_{j}\n$ 
%[text] $u\_2 = F\_2-F\_4$
%[text] $u\_3=F\_3-F\_1$
%[text] $u\_4=\\tau\_1-\\tau\_2+\\tau\_3-\\tau\_4$
Asys = [zeros(6), eye(6); % Spatial and angular velocities %[output:group:854f83b0] %[output:8af92769]
        zeros(3), A1, zeros(3,6); % Linear acceleration %[output:8af92769]
        zeros(3,6), zeros(3), A2] % Angular acceleration %[output:group:854f83b0] %[output:8af92769]
Bsys = [zeros(6,4); B1, zeros(3); zeros(3,1), B2] %[output:8dac1ee2]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"inline"}
%---
%[output:276c7c91]
%   data: {"dataType":"symbolic","outputData":{"name":"To","value":"\\left(\\begin{array}{c}\n0\\\\\n0\\\\\nu_1 \n\\end{array}\\right)"}}
%---
%[output:316212f1]
%   data: {"dataType":"symbolic","outputData":{"name":"R","value":"\\left(\\begin{array}{ccc}\n\\cos \\left(\\psi \\right)\\,\\cos \\left(\\theta \\right) & \\cos \\left(\\psi \\right)\\,\\sin \\left(\\phi \\right)\\,\\sin \\left(\\theta \\right)-\\cos \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right) & \\sin \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right)+\\cos \\left(\\phi \\right)\\,\\cos \\left(\\psi \\right)\\,\\sin \\left(\\theta \\right)\\\\\n\\cos \\left(\\theta \\right)\\,\\sin \\left(\\psi \\right) & \\cos \\left(\\phi \\right)\\,\\cos \\left(\\psi \\right)+\\sin \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right)\\,\\sin \\left(\\theta \\right) & \\cos \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right)\\,\\sin \\left(\\theta \\right)-\\cos \\left(\\psi \\right)\\,\\sin \\left(\\phi \\right)\\\\\n-\\sin \\left(\\theta \\right) & \\cos \\left(\\theta \\right)\\,\\sin \\left(\\phi \\right) & \\cos \\left(\\phi \\right)\\,\\cos \\left(\\theta \\right)\n\\end{array}\\right)"}}
%---
%[output:5238622f]
%   data: {"dataType":"symbolic","outputData":{"name":"LinearAccel","value":"\\left(\\begin{array}{c}\n\\frac{u_1 \\,{\\left(\\sin \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right)+\\cos \\left(\\phi \\right)\\,\\cos \\left(\\psi \\right)\\,\\sin \\left(\\theta \\right)\\right)}}{m}\\\\\n-\\frac{u_1 \\,{\\left(\\cos \\left(\\psi \\right)\\,\\sin \\left(\\phi \\right)-\\cos \\left(\\phi \\right)\\,\\sin \\left(\\psi \\right)\\,\\sin \\left(\\theta \\right)\\right)}}{m}\\\\\n\\frac{u_1 \\,\\cos \\left(\\phi \\right)\\,\\cos \\left(\\theta \\right)}{m}-g\n\\end{array}\\right)"}}
%---
%[output:6ce87ca7]
%   data: {"dataType":"symbolic","outputData":{"name":"sys_linearized","value":"\\left(\\begin{array}{c}\n\\frac{u_1 \\,{\\left(\\theta +\\phi \\,\\psi \\right)}}{m}\\\\\n-\\frac{u_1 \\,{\\left(\\phi -\\psi \\,\\theta \\right)}}{m}\\\\\n\\frac{u_1 }{m}-g\n\\end{array}\\right)"}}
%---
%[output:4d998ba5]
%   data: {"dataType":"symbolic","outputData":{"name":"A1","value":"\\left(\\begin{array}{ccc}\n0 & g & 0\\\\\n-g & 0 & 0\\\\\n0 & 0 & 0\n\\end{array}\\right)"}}
%---
%[output:4502c4ff]
%   data: {"dataType":"symbolic","outputData":{"name":"B1","value":"\\left(\\begin{array}{c}\n0\\\\\n0\\\\\n\\frac{1}{m}\n\\end{array}\\right)"}}
%---
%[output:6e50ecf2]
%   data: {"dataType":"symbolic","outputData":{"name":"Inertial","value":"\\left(\\begin{array}{ccc}\n\\mathrm{Ixx} & 0 & 0\\\\\n0 & \\mathrm{Iyy} & 0\\\\\n0 & 0 & \\mathrm{Izz}\n\\end{array}\\right)"}}
%---
%[output:903d9ffb]
%   data: {"dataType":"symbolic","outputData":{"name":"S","value":"\\left(\\begin{array}{ccc}\n1 & \\sin \\left(\\phi \\right)\\,\\tan \\left(\\theta \\right) & \\cos \\left(\\phi \\right)\\,\\tan \\left(\\theta \\right)\\\\\n0 & \\cos \\left(\\phi \\right) & -\\sin \\left(\\phi \\right)\\\\\n0 & \\frac{\\sin \\left(\\phi \\right)}{\\cos \\left(\\theta \\right)} & \\frac{\\cos \\left(\\phi \\right)}{\\cos \\left(\\theta \\right)}\n\\end{array}\\right)"}}
%---
%[output:1d56dcac]
%   data: {"dataType":"symbolic","outputData":{"name":"S","value":"\\left(\\begin{array}{ccc}\n1 & \\phi \\,\\theta  & \\theta \\\\\n0 & 1 & -\\phi \\\\\n0 & \\phi  & 1\n\\end{array}\\right)"}}
%---
%[output:0d2a95eb]
%   data: {"dataType":"symbolic","outputData":{"name":"centripetalForce","value":"\\left(\\begin{array}{c}\n\\mathrm{Izz}\\,q\\,r-\\mathrm{Iyy}\\,q\\,r\\\\\n\\mathrm{Ixx}\\,p\\,r-\\mathrm{Izz}\\,p\\,r\\\\\n\\mathrm{Iyy}\\,p\\,q-\\mathrm{Ixx}\\,p\\,q\n\\end{array}\\right)"}}
%---
%[output:2d48081e]
%   data: {"dataType":"symbolic","outputData":{"name":"MB","value":"\\left(\\begin{array}{c}\n\\frac{u_2 }{L}\\\\\n\\frac{u_3 }{L}\\\\\n\\frac{u_4 }{k_{\\textrm{drag}} }\n\\end{array}\\right)"}}
%---
%[output:934bbd14]
%   data: {"dataType":"symbolic","outputData":{"name":"AngularAccel","value":"\\left(\\begin{array}{c}\n\\frac{\\frac{u_2 }{L}+\\mathrm{Iyy}\\,q\\,r-\\mathrm{Izz}\\,q\\,r}{\\mathrm{Ixx}}\\\\\n\\frac{\\frac{u_3 }{L}-\\mathrm{Ixx}\\,p\\,r+\\mathrm{Izz}\\,p\\,r}{\\mathrm{Iyy}}\\\\\n\\frac{\\frac{u_4 }{k_{\\textrm{drag}} }+\\mathrm{Ixx}\\,p\\,q-\\mathrm{Iyy}\\,p\\,q}{\\mathrm{Izz}}\n\\end{array}\\right)"}}
%---
%[output:92d320fc]
%   data: {"dataType":"symbolic","outputData":{"name":"A2","value":"\\left(\\begin{array}{ccc}\n0 & \\frac{\\mathrm{Iyy}\\,r-\\mathrm{Izz}\\,r}{\\mathrm{Ixx}} & \\frac{\\mathrm{Iyy}\\,q-\\mathrm{Izz}\\,q}{\\mathrm{Ixx}}\\\\\n-\\frac{\\mathrm{Ixx}\\,r-\\mathrm{Izz}\\,r}{\\mathrm{Iyy}} & 0 & -\\frac{\\mathrm{Ixx}\\,p-\\mathrm{Izz}\\,p}{\\mathrm{Iyy}}\\\\\n\\frac{\\mathrm{Ixx}\\,q-\\mathrm{Iyy}\\,q}{\\mathrm{Izz}} & \\frac{\\mathrm{Ixx}\\,p-\\mathrm{Iyy}\\,p}{\\mathrm{Izz}} & 0\n\\end{array}\\right)"}}
%---
%[output:000d61fb]
%   data: {"dataType":"symbolic","outputData":{"name":"A2","value":"\\left(\\begin{array}{ccc}\n0 & 0 & 0\\\\\n0 & 0 & 0\\\\\n0 & 0 & 0\n\\end{array}\\right)"}}
%---
%[output:46e0d62d]
%   data: {"dataType":"symbolic","outputData":{"name":"B2","value":"\\left(\\begin{array}{ccc}\n\\frac{1}{\\mathrm{Ixx}\\,L} & 0 & 0\\\\\n0 & \\frac{1}{\\mathrm{Iyy}\\,L} & 0\\\\\n0 & 0 & \\frac{1}{\\mathrm{Izz}\\,k_{\\textrm{drag}} }\n\\end{array}\\right)"}}
%---
%[output:8af92769]
%   data: {"dataType":"symbolic","outputData":{"name":"Asys","value":"\\left(\\begin{array}{cccccccccccc}\n0 & 0 & 0 & 0 & 0 & 0 & 1 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 1 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 1 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 1 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 1 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 1\\\\\n0 & 0 & 0 & 0 & g & 0 & 0 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & -g & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0 & 0\n\\end{array}\\right)"}}
%---
%[output:8dac1ee2]
%   data: {"dataType":"symbolic","outputData":{"name":"Bsys","value":"\\left(\\begin{array}{cccc}\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n0 & 0 & 0 & 0\\\\\n\\frac{1}{m} & 0 & 0 & 0\\\\\n0 & \\frac{1}{\\mathrm{Ixx}\\,L} & 0 & 0\\\\\n0 & 0 & \\frac{1}{\\mathrm{Iyy}\\,L} & 0\\\\\n0 & 0 & 0 & \\frac{1}{\\mathrm{Izz}\\,k_{\\textrm{drag}} }\n\\end{array}\\right)"}}
%---
