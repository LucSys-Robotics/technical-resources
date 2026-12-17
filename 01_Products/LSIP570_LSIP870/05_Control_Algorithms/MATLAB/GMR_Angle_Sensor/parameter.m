clc
m = 0.0923;						% Pendulum rod mass
M = 0.1945; 					% Carriage mass
l = 0.1950; 					% Distance from rod center of mass to pivot
J = 0.0029; 					% Rod moment of inertia about its center of mass
g = 9.8; 						% Gravitational acceleration
R = 3.75; 						% Armature resistance
r = 0.018; 						% Timing-pulley radius
K_m = 0.183; 					% Motor torque constant
K_e = 0.232; 					% Back-EMF constant
I = 7.083e-06; 					% Pulley inertia about the motor shaft
Q_eq = m*J+(J+m*l^2)*(M+I/r^2);
A_22 = -(K_m*K_e*(J+m*l^2))/(Q_eq*R*r^2);
A_23 = -(m^2*l^2*g)/Q_eq;
A_42 = (m*l*K_m*K_e)/(Q_eq*R*r^2);
A_43 = (m*g*l*(M+m+I/r^2))/Q_eq;
B_21 = (K_m*(J+m*l^2))/(Q_eq*R*r);
B_41 = -(m*l*K_m)/(Q_eq*R*r);
A = [0 1 0 0; 0 A_22/2 A_23 0; 0 0 0 1; 0 A_42/2 A_43 0];
B = [0; B_21/2; 0; B_41/2];
C = [1 0 0 0; 0 0 1 0]; 
D =[0 0]';
Ts = 0.020; 						% Sampling interval
t = 0:Ts:8;
u = zeros(size(t));
[G,H] = c2d(A,B,Ts); 			    % Discretize the continuous-time system
x0 = [0; 0; 0.1745; 0]; 			% Set the initial state
Tc = ctrb(G,H);
if (rank(Tc)==4)
    fprintf('The system is controllable!\n');
    Q = [12000 0 0 0; 0 0 0 0; 0 0 2000 0; 0 0 0 0];	 % Q matrix
    R = 1;											     % R matrix
    K = dlqr(G,H,Q,R); 			% Calculate the state-feedback gain; inspect the resulting values
    G2 = G-H*K;
    y = dlsim(G2,H,C,D,u,x0);
    subplot(2,1,1)
    plot(t,y(:,1),'b','LineWidth',1.5);
    grid on
    xlabel('Time(s)');
    ylabel('Displacement(m)');
    subplot(2,1,2)
    plot(t,y(:,2),'b','LineWidth',1.5);
    grid on
    xlabel('Time(s)');
    ylabel('Angle(rad)');
end
K