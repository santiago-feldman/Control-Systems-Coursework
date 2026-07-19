% Matriz del sistema a lazo cerrado
A = [0 1000/47; -10 -15.08];

% Matriz Q propuesta
Q = [1 0; 0 1];

% Calculo la matriz P
P = lyap(A', Q)

% Autovalores de P
eig(P)

% Función de Lyapunov
x1_rango = -4:0.5:4;
x2_rango = -4:0.5:4;
[x1, x2] = meshgrid(x1_rango, x2_rango);

V = zeros(size(x1));

for i = 1:size(x1,1)
    for j = 1:size(x1,2)
        x = [x1(i,j); x2(i,j)]; % Vector x
        V(i,j) = x' * P * x; % Calculo V
    end
end

figure;
surf(x1, x2, V);
xlabel('$x_1$', 'Interpreter', 'latex');
ylabel('$x_2$', 'Interpreter', 'latex');
zlabel('$V(x_1,x_2)$', 'Interpreter', 'latex');
colorbar;

% Derivada de la función de Lyapunov
dV = zeros(size(x1));

for i = 1:size(x1,1)
    for j = 1:size(x1,2)
        x = [x1(i,j); x2(i,j)]; % Vector x
        dV(i,j) = -x' * Q * x; % Calculo V
    end
end

figure;
surf(x1, x2, dV);
xlabel('$x_1$', 'Interpreter', 'latex');
ylabel('$x_2$', 'Interpreter', 'latex');
zlabel('$\dot{V}(x_1, x_2)$', 'Interpreter', 'latex');
colorbar;
