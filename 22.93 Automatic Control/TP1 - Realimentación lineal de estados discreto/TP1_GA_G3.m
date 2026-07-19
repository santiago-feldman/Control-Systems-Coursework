syms s;

% Matrices del espacio de estados en forma continua
A = [0, 1000/47; 0, 0];
B = [0; 10];
C = [1, 0];
D = 0;
sysc = ss(A, B, C, D);

% Transferencia del sistema a lazo abierto
[num, den] = ss2tf(A, B, C, D);
disp('Transferencia del sistema:');
T = tf(num, den)

% Determino si el sistema es controlable
Cmcont = ctrb(A, B)
RankCmcont = rank(Cmcont);

disp('Controlabilidad del sistema en forma continua:');
disp(det(Cmcont) ~= 0);

% Parámetros de la respuesta transitoria
xi = 0.51693
wn = 14.5865

% Polos del Pole Placement
Re = -xi*wn;
Im = 1j*wn*sqrt(1-xi^2);
cp = [Re+Im, Re-Im];

disp('Polos:');
disp(cp);

% Ganancias del Pole Placement
K = acker(A, B, cp);

disp('Ganancias del Pole Placement en forma continua:');
disp(K);

% Matriz del sistema a lazo cerrado
Acl = A-B*K;

[num, den] = ss2tf(Acl, B, C, D);
Tcl = tf(num, den);
Tcl = minreal(Tcl)
step(Tcl)

syms z;
Ts = 0.01; % Tiempo de muestreo seleccionado

% Matrices del espacio de estados en forma discreta
sysd = c2d(sysc, Ts, 'zoh');
G = sysd.A
H = sysd.B

% Determino si el sistema es controlable
Cm = ctrb(G, H)
Rank = rank(Cm)

disp('Controlabilidad:');
disp(det(Cm) ~= 0);

% Polos del Pole Placement discreto
cpz = exp(cp * Ts)

% Ganancias del Pole Placement discreto
Kd = acker(G, H, double(cpz));


disp('Ganancias del Pole Placement en forma discreta:');
disp(Kd);

% Matriz del sistema a lazo cerrado
Gcl = G-H*Kd;

sysd_cl = ss(Gcl, H, sysd.C, sysd.D, Ts);

Kpre = 1/dcgain(sysd_cl)

step(sysd_cl*Kpre)
