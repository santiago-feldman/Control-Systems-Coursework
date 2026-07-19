clear all;
clc;
s=tf('s');

%Km medida, Ra medida, Jm calculada a partir de mediciones
Km=0.004;
Kb=Km;
Ra=8.57;
Jm=2.4609375e-6;
Nengranage=1/18;

% Constantes de potenciómetro y tacómetro
Kpote=0.07932287;
Ktaco=0.0381;

% Transferencia a lazo abierto
Tmotor=feedback(Km/(Jm*Ra*s), Kb)*Nengranage % Transferencia del motor a lazo abierto
Tol=Tmotor*(1/s); % Transferencia total a lazo abierto

ol_stepresponse=stepinfo(Tmotor);
tr_ol=ol_stepresponse.RiseTime

T_MotyTaco=feedback(Tmotor,Ktaco) %Transferencia del motor realimentado con tacómetro
Tplanta=minreal(feedback(T_MotyTaco*(1/s),Kpote)) %Transferencia del motor realimentado con tacómetro y potenciómetro

[Num, Den]=tfdata(Tol,'v');
[A, B, C, D]=tf2ss(Num, Den);
Cont_ss=ss(A,B,C,D) %espacio de estados (continuo)

%frecuencia natural y amortiguamiento
[wn, Zeta_base]=damp(Cont_ss)
Cont_ss_stepresponse=stepinfo(Cont_ss);
tr_base=Cont_ss_stepresponse.RiseTime
Zeta_desired=sqrt(2)/2
tr_desired=0.25*tr_ol
wn_desired=acos(Zeta_desired)/((tr_desired/2)*sqrt(1-(Zeta_desired)^2))

%polos a lazo cerrado
pole_1=-Zeta_desired*wn_desired+i*wn_desired*sqrt(1-Zeta_desired^2)
pole_2=-Zeta_desired*wn_desired-i*wn_desired*sqrt(1-Zeta_desired^2)
Ts=0.01;
PolesDisc=[exp(pole_1*Ts) exp(pole_2*Ts)]

%Discretizamos la planta
Disc_ss=c2d(ss(A,B,C,D),Ts,'zoh')
G=Disc_ss.A
H=Disc_ss.B
Cd=Disc_ss.C
Cmd=ctrb(G,H)
Cmd_Rank=rank(Cmd) %verificamos controlabilidad

%Calculo de constantes de realimentacion para aplicar al arduino
Kd=acker(G,H,PolesDisc)
Gcl=G-H*Kd
Disc_ss_cl=ss(Gcl,H,Cd,0,Ts)
Tdcl=tf(Disc_ss_cl) %Transferencia final
Disc_ss_stepresponse=stepinfo(Disc_ss_cl);
tr_final=Disc_ss_stepresponse.RiseTime %Tiempo de rise final

%Constantes para el script de Arduino (inicial):
Ktaco_micro=Kd(1)/Ktaco % Kdtaco/Ktaco
Kpote_micro=Kd(2)/Kpote % Kdpote/Kpote

%Control Integral:
%Recordar que el diagrama de bloques es un multiplicador Ts seguido de un sumador realimentador POSITIVO z^-1 y luego Ki
Ga=[G zeros(2,1);-Ts*Disc_ss.C 1]
Ha=[H;0]
Cda=[Disc_ss.C 0]
Har=[0;0;Ts]
Poles_integrador_disc=[exp(pole_1*Ts) exp(pole_2*Ts) 0] %Se pone el polo en el infinito de Z
Kcd=acker(Ga,Ha,Poles_integrador_disc) %recordar que Ki sale de aca, para el polo del integrador
Gacl=Ga-Ha*Kcd

%Sistema final
Disc_ss_icl=ss(Gacl,Har,Cda,0,Ts)
Tdicl=tf(Disc_ss_icl)

%Caracteristicas del sistema final y tiempo de rise final
Disc_ss_i_stepresponse=stepinfo(Disc_ss_icl);
tr_final=Disc_ss_i_stepresponse.RiseTime

%Constantes para el script de Arduino (final):
Ktaco_micro_i=Kcd(1)/Ktaco
Kpote_micro_i=Kcd(2)/Kpote
