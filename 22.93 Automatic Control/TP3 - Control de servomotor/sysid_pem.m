% Mediciones
obs = readtable('scope_sqr_1.csv', NumHeaderLines=2); % columnas: | t | r | y |

% Datos obtenidos del CSV
t = table2array(obs(:,1)); % Tiempo
u = table2array(obs(:,2)); % Entrada
y = table2array(obs(:,3)); % Salida

To = 0.01; % Período de muestreo del osciloscopio
Ts = 0.01; % Período de muestreo del sistema en tiempo discreto

% Sistema obtenido a partir de las mediciones
syst = iddata(y,u,To);
N = size(syst.SamplingInstants); %Cantidad de muestras: N(1)

% Gráfico de las mediciones
figure;
plot(t(1:N(1)), u(1:N(1)), 'b', 'DisplayName', 'Entrada u(k)');
hold on;
plot(t(1:N(1)), y(1:N(1)), 'r', 'DisplayName', 'Salida y(k)');
hold off;
xlabel('Tiempo (s)');
ylabel('Amplitud (V)');
legend show;
grid on;

% Modelo (PEM)
figure;
model = pem(syst,'P3U') % Dos polos + polo del integrador

% Transferencia continua del modelo
conttf = idtf(model)

% Discretización de la función transferencia
disctf = c2d(conttf, Ts)

% Comparación entre mediciones y modelo
compare(model, syst)
title('');
grid on;
