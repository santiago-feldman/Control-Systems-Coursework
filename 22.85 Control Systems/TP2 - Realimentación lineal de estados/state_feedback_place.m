%Calcula k1 y k2 para hacer Realimentación Lineal de Estados
%para que tenga polos en (-3.54+j14.148) y (-3.54-j14.148).
R1=100E3;
R2=47E3;
C1=1E-6;
C2=1E-6;
clc

A= [0 -1/(R2*C2);
0 0]

B= [0;
-1/(R1*C1)]

C= [1 0]

D= [0]

%Calcula la transferencia a lazo abierto.
[numG,denG] = ss2tf(A,B,C,D); %convierte a la forma TF
G= tf(numG, denG);
minreal(G)

%Calcula la matriz de controlabilidad.
Cm=ctrb(A,B)
%Encuentra el rango de la matriz controlabilidad.
Rank=rank(Cm)

%autovalores de A
AutovaloresAOriginal =eig(A)

%Determina las ganancias de realimentación para los polos a lazo cerrado propuestos.
cp=[-7.075+j*12.7532, -7.075-j*12.7532]
k=place(A,B,cp)

%Calcula la matriz del sistema a lazo cerrado.
Acl =A-B*k

%autovalores de Acl
AutovaloresARealim=eig(Acl)

%Calcula la transferencia a lazo cerrado.
[numT,denT] = ss2tf(Acl ,B,C,D); %convierte a la forma TF
T= tf(numT, denT);
minreal(T)

ess=1-dcgain(T)
