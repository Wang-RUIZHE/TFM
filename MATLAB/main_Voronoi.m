% VERSION ULTRARRAPIDA: reduce la geometria proxy de arcos para evitar miles de candidatos.
clc;
close all;

%% ========================================================================
% 1. 参数设置
% ========================================================================

limites = [0 8 0 7];

nMuestrasRecta = 80;
nMuestrasParabola = 55;
nMuestrasAristaArista = 180;

% 网格分辨率：用于老师给出的 Punto-Arco 与 Arco-Recta 等距公式
nMuestrasFormula = 120;
tolFormula = 1.0e-2;

% Modo rápido: evita dibujar todos los candidatos y reduce el muestreo
modoRapido = true; 
maxPuntosCurvaFormula = 220;

tolIgualdad = 1e-5;
tolVoronoi = 1.0e-2;
tolProyeccion = 1e-6;

minPuntosSegmento = 2;
radioRobot = 0.12;

% 路径规划参数
% 起点和终点必须位于外边界内部，并且不能位于内部障碍物中。
puntoInicial = [2.25 2.30];      % 机器人起点
puntoFinal   = [5.70 4.70];      % 机器人终点

% 将连续 Voronoi 曲线离散成图节点时使用的参数
pasoMuestreoGrafo = 0.035;        % 相邻图节点的大约间距
toleranciaUnion = 0.065;          % 合并相邻曲线端点的距离
numeroConexionesTerminal = 12;    % 起点/终点连接的最近可见节点数

%% Seleccion del escenario (1 = original, 2 = demostracion)
% Los vertices de la frontera exterior son generadores Punto.
% IMPORTANTE: en un contorno exterior rectangular convexo, sus esquinas
% no suelen ser los elementos mas cercanos desde el espacio libre.
escenario = 5;
obstaculosOriginales = definirEscenario(escenario);
if escenario==2 || escenario==3 || escenario==4 || escenario==5
 if escenario==4 || escenario==5
  limites=[0 10 0 8];
  puntoInicial=[0.75 0.75]; puntoFinal=[9.25 7.25];
 else
 limites=[0 10 0 8];
 puntoInicial=[1.1 1.0]; puntoFinal=[8.9 7.0];
 end
end
nPuntosArco=24;
E=configurarEntorno(obstaculosOriginales,radioRobot,nPuntosArco);
obstaculos=E.obstaculos; vertices=E.vertices; aristas=E.aristas;
segmentosExpandidos=E.segmentosExpandidos; arcosExpandidos=E.arcosExpandidos;
puntosFormula=E.puntosFormula; radioColision=E.radioColision;
fprintf('Escenario %d: %d obstaculos, %d vertices, %d aristas, %d arcos\n', ...
 escenario,numel(obstaculos),size(vertices,1),size(aristas,1),numel(arcosExpandidos));
% Diagnostico de vertices de la frontera exterior (obs == 0)
idsExterior = find(vertices(:,4)==0 & vertices(:,5)>0.5);
fprintf('Vertices generadores de la frontera exterior: %d\n',numel(idsExterior));
disp(vertices(idsExterior,1:3));

%% Generacion de las seis familias
ticCandidatos = tic;

candidatos.rectas = generarPuntoPunto( ...
    vertices, limites, nMuestrasRecta);

candidatos.parabolas = generarPuntoArista( ...
    vertices, aristas, limites, nMuestrasParabola);

candidatos.bisectrices = generarAristaArista( ...
    vertices, aristas, limites, nMuestrasAristaArista);

% ------------------------------------------------------------------------
% 老师给出的两类距离公式：
% 1) Punto-Arco:
%    ||X-C|| - R = ||X-P||
% 2) Arco-Recta:
%    ||X-C|| - R = |A*x+B*y+C0|/sqrt(A^2+B^2)
% 这里先利用等值线 F(X)=0 生成候选曲线，再进行有限圆弧、有限线段、
% 最近生成元和自由空间检查。
candidatos.puntoArco = generarPuntoArcoFormula( ...
    puntosFormula,arcosExpandidos,limites,nMuestrasFormula,maxPuntosCurvaFormula);

candidatos.arcoRecta = generarArcoRectaFormula( ...
    arcosExpandidos,segmentosExpandidos,limites,nMuestrasFormula,maxPuntosCurvaFormula);

% 3) Arco-Arco:
%    | ||X-C1|| - R1 | = | ||X-C2|| - R2 |
% Para radios iguales y puntos exteriores, la curva se reduce a la
% mediatriz de los centros, pero se conserva la fórmula general.
candidatos.arcoArco = generarArcoArcoFormula( ...
    arcosExpandidos,limites,nMuestrasFormula,maxPuntosCurvaFormula);

fprintf('Candidatos Punto-Punto:   %d\n', numel(candidatos.rectas));
fprintf('Candidatos Punto-Arista:  %d\n', numel(candidatos.parabolas));
fprintf('Candidatos Arista-Arista: %d\n', numel(candidatos.bisectrices));
fprintf('Candidatos Punto-Arco:    %d\n', numel(candidatos.puntoArco));
fprintf('Candidatos Arco-Recta:    %d\n', numel(candidatos.arcoRecta));
fprintf('Candidatos Arco-Arco:     %d\n', numel(candidatos.arcoArco));
fprintf('Tiempo de generación de candidatos: %.2f s\n', toc(ticCandidatos));

%% Recorte y validacion
ticRecorte = tic;

ticRecorte = tic;
voronoi = recorteVoronoi('clasico', ...
    candidatos, ...
    vertices, ...
    aristas, ...
    obstaculos, ...
    tolIgualdad, ...
    tolVoronoi, ...
    tolProyeccion, ...
    minPuntosSegmento, ...
    radioColision, ...
    arcosExpandidos);

fprintf('Tiempo recorte clásico: %.2f s\n',toc(ticRecorte));

ticArcos = tic;
[voronoi.puntoArco,voronoi.arcoRecta,voronoi.arcoArco] = recorteVoronoi('arcos', ...
    candidatos.puntoArco,candidatos.arcoRecta,candidatos.arcoArco, ...
    puntosFormula,segmentosExpandidos,arcosExpandidos, ...
    obstaculos,tolFormula,tolVoronoi,minPuntosSegmento);
fprintf('Tiempo recorte con arcos: %.2f s\n',toc(ticArcos));

voronoi=ajustarTransicionesVoronoi(voronoi,obstaculos,vertices,aristas,radioColision);

%% Diagnostico: candidatos frente a segmentos validos
familias={'rectas','parabolas','bisectrices','puntoArco','arcoRecta','arcoArco'};
for i=1:numel(familias)
 nombre=familias{i};
 fprintf('%-15s candidatos=%4d, validos=%4d\n',nombre,numel(candidatos.(nombre)),numel(voronoi.(nombre)));
end

%% Diagnostico independiente (se ejecuta aunque falle Dijkstra)
diagnosticarRelacionesVoronoi(voronoi,candidatos,obstaculos,limites,vertices);

%% Construccion del grafo y planificacion
[nodosGrafo,aristasGrafo]=construirGrafoVoronoiModulo( ...
 voronoi,obstaculos,pasoMuestreoGrafo,toleranciaUnion,vertices,aristas,radioColision);
fprintf('Grafo: %d nodos, %d aristas\n',size(nodosGrafo,1),size(aristasGrafo,1));
if ~isempty(aristasGrafo) && size(aristasGrafo,2)>=2 && ~isempty(nodosGrafo)
 Gdiag=graph(aristasGrafo(:,1),aristasGrafo(:,2),[],size(nodosGrafo,1));
 fprintf('Componentes conexas: %d\n',max(conncomp(Gdiag)));
end
try
 P=planificarRuta(nodosGrafo,aristasGrafo,puntoInicial,puntoFinal, ...
  obstaculos,numeroConexionesTerminal,vertices,aristas,radioColision);
catch ME
 fprintf(2,'PLANIFICACION FALLIDA: %s\n',ME.message);
 fprintf('El Voronoi se ha calculado, pero no se inventa una ruta.\n');
 % No se muestra una ruta no validada. Revise las componentes del grafo.
 figure('Name','Voronoi sin ruta'); hold on; axis equal; grid on;
 xlim(limites(1:2)); ylim(limites(3:4));
 title('Diagrama calculado - sin ruta factible validada');
 for kk=1:numel(obstaculos)
  q=obstaculos{kk};
  if kk==1, plot([q(:,1);q(1,1)],[q(:,2);q(1,2)],'k-','LineWidth',2);
  else, fill(q(:,1),q(:,2),[0.88 0.88 0.88],'EdgeColor','k'); end
 end
 for kk=1:numel(familias)
  cc=voronoi.(familias{kk});
  for jj=1:numel(cc)
   if isfield(cc,'puntos'), xy=cc(jj).puntos;
   elseif isfield(cc,'P'), xy=cc(jj).P;
   else, continue;end
   if isnumeric(xy) && size(xy,2)==2,plot(xy(:,1),xy(:,2));end
  end
 end
 resultado=E;
 resultado.candidatos=candidatos;
 resultado.voronoi=voronoi;
 resultado.limites=limites;
 resultado.planificacion=[];
 resultado.escenario=escenario;
 assignin('base','resultado',resultado);
 return;
end
fprintf('Coste de la ruta: %.6f\n',P.Coste);
if isempty(voronoi.rectas) || isempty(voronoi.parabolas) || isempty(voronoi.puntoArco)
 fprintf(['AVISO: una o mas relaciones con Punto no tienen curvas validas.\n' ...
 'Verificar las esquinas concavas y la distancia global a arcos\n' ...
 'mas proximos en el espacio libre. No se deben forzar curvas invalidas.\n']);
end
visualizarResultados(E,candidatos,voronoi,P,limites,radioRobot,modoRapido);

resultado=E;
resultado.candidatos=candidatos;
resultado.voronoi=voronoi;
resultado.limites=limites;
resultado.planificacion=P;
resultado.escenario=escenario;
%% Exportar el grafo de Voronoi a ROS2

% 每条图边对应两个节点的坐标
edges_csv = [
    nodosGrafo(aristasGrafo(:,1),1), ...
    nodosGrafo(aristasGrafo(:,1),2), ...
    nodosGrafo(aristasGrafo(:,2),1), ...
    nodosGrafo(aristasGrafo(:,2),2)
];

% 导出 Voronoi 图边
writematrix(edges_csv, 'voronoi_edges.csv');

% 保存规划结果，供下一步提取真实路径
save('voronoi_resultado.mat', ...
     'P', 'nodosGrafo', 'aristasGrafo', ...
     'puntoInicial', 'puntoFinal');

disp('Exportacion a ROS2 completada');