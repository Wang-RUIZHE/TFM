function visualizarResultados(E,candidatos,voronoi,P,limites,radioRobot,modoRapido)
obstaculosOriginales=E.obstaculosOriginales;
obstaculos=E.obstaculos;
vertices=E.vertices;
puntoInicial=P.puntoInicial; puntoFinal=P.puntoFinal;
nodosCompletos=P.nodos; Camino=P.Camino;
colorPuntoPunto=[0.0000 0.4470 0.7410];
colorPuntoArista=[0.8500 0.3250 0.0980];
colorAristaArista=[0.4660 0.6740 0.1880];
colorPuntoArco=[0.4940 0.1840 0.5560];
colorArcoRecta=[0.3010 0.7450 0.9330];
colorArcoArco=[0.9290 0.6940 0.1250];
% 5.1 绘制原始环境与膨胀环境
% ========================================================================
figure('Name','Entorno original y expandido');
hold on;
axis equal;
grid on;
box on;
xlim(limites(1:2));
ylim(limites(3:4));
xlabel('X');
ylabel('Y');
title('Expansión explícita del entorno');
dibujarObstaculosComparacion(obstaculosOriginales,obstaculos);
scatter(puntoInicial(1),puntoInicial(2),40,[0.10 0.60 0.10],'filled');
scatter(puntoFinal(1),puntoFinal(2),40,[0.65 0.10 0.65],'filled');

%% ========================================================================
% 6. 绘制全部候选特征
% ========================================================================

if ~modoRapido
figure('Name','Todos los candidatos');
hold on;
axis equal;
grid on;
box on;
xlim(limites(1:2));
ylim(limites(3:4));
xlabel('X');
ylabel('Y');
title('Candidatos Voronoi, incluyendo Punto-Arco y Arco-Recta');

dibujarObstaculos(obstaculos);
dibujarVertices(vertices);
dibujarFeatures(candidatos.rectas,'--',0.8,colorPuntoPunto,'Point-Point');
dibujarFeatures(candidatos.parabolas,':',1.0,colorPuntoArista,'Point-Edge');
dibujarFeatures(candidatos.bisectrices,'-.',1.1,colorAristaArista,'Edge-Edge');
dibujarFeatures(candidatos.puntoArco,'--',1.2,colorPuntoArco,'Point-Arc');
dibujarFeatures(candidatos.arcoRecta,':',1.2,colorArcoRecta,'Arc-Line');
dibujarFeatures(candidatos.arcoArco,'--',1.3,colorArcoArco,'Arc-Arc');
legend('Location','bestoutside');
end

%% ========================================================================
% 7. 绘制最终裁剪结果
% ========================================================================

figure('Name','Voronoi completo recortado');
hold on;
axis equal;
grid on;
box on;
xlim(limites(1:2));
ylim(limites(3:4));
xlabel('X');
ylabel('Y');
title('Voronoi recortado sobre el entorno expandido');

dibujarObstaculos(obstaculos);
dibujarVertices(vertices);
dibujarFeatures(voronoi.rectas,'-',2.2,colorPuntoPunto,'Point-Point');
dibujarFeatures(voronoi.parabolas,'-',2.2,colorPuntoArista,'Point-Edge');
dibujarFeatures(voronoi.bisectrices,'-',2.5,colorAristaArista,'Edge-Edge');
dibujarFeatures(voronoi.puntoArco,'-',2.3,colorPuntoArco,'Point-Arc');
dibujarFeatures(voronoi.arcoRecta,'-',2.3,colorArcoRecta,'Arc-Line');
dibujarFeatures(voronoi.arcoArco,'-',2.4,colorArcoArco,'Arc-Arc');
legend('Location','bestoutside');

%% ========================================================================
% 11. 绘制避障路径
% ========================================================================

figure('Name','Ruta de evitación de obstáculos');
hold on;
axis equal;
grid on;
box on;
xlim(limites(1:2));
ylim(limites(3:4));

xlabel('X');
ylabel('Y');
title('Ruta sobre el diagrama de Voronoi mediante Dijkstra');

dibujarObstaculos(obstaculos);

dibujarFeatures(voronoi.rectas,'-',1.2,colorPuntoPunto,'');
dibujarFeatures(voronoi.parabolas,'-',1.2,colorPuntoArista,'');
dibujarFeatures(voronoi.bisectrices,'-',1.3,colorAristaArista,'');
dibujarFeatures(voronoi.puntoArco,'-',1.3,colorPuntoArco,'');
dibujarFeatures(voronoi.arcoRecta,'-',1.3,colorArcoRecta,'');
dibujarFeatures(voronoi.arcoArco,'-',1.3,colorArcoArco,'');

segmentosCamino = convertirCaminoEnRectas(nodosCompletos,Camino);
lineasCamino = dib_rectas2(segmentosCamino,[0.10 0.10 0.10]);
set(lineasCamino,'LineWidth',2,'HandleVisibility','off');

scatter(puntoInicial(1),puntoInicial(2),40,...
    [0.10 0.60 0.10],'filled','HandleVisibility','off');

scatter(puntoFinal(1),puntoFinal(2),40,...
    [0.65 0.10 0.65],'filled','HandleVisibility','off');

dibujarRobotCircular(puntoInicial,radioRobot);
dibujarRobotCircular(puntoFinal,radioRobot);

text(puntoInicial(1)+0.05,puntoInicial(2)-0.03,'Start','FontWeight','bold');
text(puntoFinal(1)+0.05,puntoFinal(2)+0.02,'Goal','FontWeight','bold');

legend off

end


function dibujarObstaculos(obstaculos)

for i = 1:numel(obstaculos)

    P = obstaculos{i};
    Pc = [P;P(1,:)];

    if i==1
        plot(Pc(:,1),Pc(:,2),'k-', ...
            'LineWidth',2.5, ...
            'DisplayName','Workspace boundary');
    else
        fill(P(:,1),P(:,2),[0.88 0.88 0.88], ...
            'EdgeColor','k', ...
            'LineWidth',2.5, ...
            'DisplayName','Obstacle');
    end
end

end


%% ########################################################################

function dibujarVertices(vertices)

idx = true(size(vertices,1),1);
if size(vertices,2)>=5, idx = vertices(:,5)>0.5; end
scatter(vertices(idx,2),vertices(idx,3),50,'k','filled', ...
    'DisplayName','Vertices generadores');

for i = find(idx)'

    text( ...
        vertices(i,2)+0.07, ...
        vertices(i,3)+0.07, ...
        sprintf('V%d',vertices(i,1)), ...
        'FontWeight','bold', ...
        'FontSize',9);
end

end


%% ########################################################################

function dibujarFeatures(features,estilo,grosor,color,nombre)


primeraCurva = true;

for i = 1:numel(features)

    P = features(i).puntos;

    if size(P,1)>=2

        if primeraCurva
            plot(P(:,1),P(:,2),estilo, ...
                'Color',color, ...
                'LineWidth',grosor, ...
                'HandleVisibility','off');
            primeraCurva = false;
        else
            plot(P(:,1),P(:,2),estilo, ...
                'Color',color, ...
                'LineWidth',grosor, ...
                'HandleVisibility','off');
        end
    end
end

end


%% ########################################################################

function rectas = convertirCaminoEnRectas(nodos,Camino)
% 将 Dijkstra 节点序列转换成 dib_rectas2 所需的线段矩阵。

if numel(Camino)<2
    rectas = zeros(0,4);
    return;
end

rectas = zeros(numel(Camino)-1,4);

for i = 1:numel(Camino)-1

    P1 = nodos(Camino(i),:);
    P2 = nodos(Camino(i+1),:);

    rectas(i,:) = [P1 P2];
end

end


%% ########################################################################

function dibujarRobotCircular(centro,radioRobot)
theta = linspace(0,2*pi,80);
plot(centro(1)+radioRobot*cos(theta), ...
     centro(2)+radioRobot*sin(theta),'k-','LineWidth',1.2,'HandleVisibility','off');
end

%% ########################################################################

function dibujarObstaculosComparacion(originales,expandidos)
% Original: discontinuo. Expandido: línea continua y relleno ligero.

for i = 1:numel(originales)
    P = originales{i};
    Pc = [P;P(1,:)];
    plot(Pc(:,1),Pc(:,2),'k--','LineWidth',1.0,'HandleVisibility','off');
end

for i = 1:numel(expandidos)
    P = expandidos{i};
    Pc = [P;P(1,:)];
    if i==1
        plot(Pc(:,1),Pc(:,2),'k-','LineWidth',2.5, ...
            'DisplayName','Frontera expandida');
    else
        fill(P(:,1),P(:,2),[0.88 0.88 0.88], ...
            'EdgeColor',[0.85 0.20 0.10], ...
            'LineWidth',2.0, ...
            'DisplayName','Obstáculo expandido');
    end
end
end



%% ########################################################################