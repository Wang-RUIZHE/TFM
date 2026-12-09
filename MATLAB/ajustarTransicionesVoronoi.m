function voronoi = ajustarTransicionesVoronoi(voronoi,obstaculos,vertices,aristas,radioColision)
voronoi = coserExtremosVoronoi(voronoi,0.085);
voronoi = conectarBisectricesConArcoRecta(voronoi,obstaculos,vertices,aristas,radioColision,0.28);
end


function noValido = puntoNoValidoPorEntorno(X,obstaculos)
% Debe quedar dentro de la frontera exterior y fuera de obstáculos internos.

Pext = obstaculos{1};
[inExt,onExt] = inpolygon(X(1),X(2),Pext(:,1),Pext(:,2));

if ~(inExt || onExt)
    noValido = true;
    return;
end

for i = 2:numel(obstaculos)

    P = obstaculos{i};
    [in,on] = inpolygon(X(1),X(2),P(:,1),P(:,2));

    if in && ~on
        noValido = true;
        return;
    end
end

noValido = false;

end


%% ########################################################################

function noValido = puntoNoValidoRobotCircular(X,obstaculos,vertices,aristas,radioRobot)
% El entorno ya está expandido. Cuando radioRobot == 0 basta comprobar
% pertenencia al espacio libre; recorrer todas las aristas sería redundante
% y extremadamente costoso durante el recorte Voronoi.

noValido = puntoNoValidoPorEntorno(X,obstaculos);
if noValido
    return;
end

if radioRobot <= 1e-12
    return;
end

for i = 1:size(aristas,1)
    A = obtenerVertice(vertices,aristas(i,2));
    B = obtenerVertice(vertices,aristas(i,3));
    if distanciaPuntoSegmento(X,A,B) < radioRobot
        noValido = true;
        return;
    end
end
end


%% ########################################################################

function [d,t] = distanciaPuntoSegmentoConParametro(P,A,B)

AB = B-A;
den = dot(AB,AB);

if den<1e-12
    t = 0;
    d = norm(P-A);
    return;
end

tSinLimitar = dot(P-A,AB)/den;
t = tSinLimitar;

tLimitado = max(0,min(1,tSinLimitar));
Q = A+tLimitado*AB;

d = norm(P-Q);

end


%% ########################################################################

function d = distanciaPuntoSegmento(P,A,B)

[d,~] = distanciaPuntoSegmentoConParametro(P,A,B);

end


%% ########################################################################

function P = obtenerVertice(vertices,idVertice)

fila = vertices(vertices(:,1)==idVertice,:);

if isempty(fila)
    error('No existe el vértice con id %d.',idVertice);
end

P = fila(1,2:3);

end


%% ########################################################################

function libre = segmentoLibre(P1,P2,obstaculos,vertices,aristas,radioRobot)
% 通过均匀采样检查线段是否位于可行空间内。

longitud = norm(P2-P1);
n = max(10,ceil(longitud/0.02));

t = linspace(0,1,n)';
puntos = P1+t.*(P2-P1);

libre = true;

for i = 1:size(puntos,1)

    if puntoNoValidoRobotCircular(puntos(i,:),obstaculos,vertices,aristas,radioRobot)
        libre = false;
        return;
    end
end

end


%% ########################################################################

function voronoi = coserExtremosVoronoi(voronoi,tol)
% Ajusta únicamente extremos próximos entre familias. No crea segmentos
% artificiales: dos extremos que representan la misma transición Voronoi
% reciben exactamente la misma coordenada.
nombres={'rectas','parabolas','bisectrices','puntoArco','arcoRecta','arcoArco'};
refs=zeros(0,4); % [familia feature extremo(1/2) x/y almacenados aparte]
coords=zeros(0,2);
for f=1:numel(nombres)
    L=voronoi.(nombres{f});
    for k=1:numel(L)
        P=L(k).puntos;
        if size(P,1)<2, continue; end
        refs(end+1,:)=[f k 1 0]; coords(end+1,:)=P(1,:); %#ok<AGROW>
        refs(end+1,:)=[f k 2 0]; coords(end+1,:)=P(end,:); %#ok<AGROW>
    end
end
if size(coords,1)<2, return; end
usado=false(size(coords,1),1);
for i=1:size(coords,1)
    if usado(i), continue; end
    d=sqrt(sum((coords-coords(i,:)).^2,2));
    grupo=find(d<=tol);
    % Exige al menos dos curvas distintas para coser.
    pares=unique(refs(grupo,1:2),'rows');
    if size(pares,1)<2, continue; end
    q=mean(coords(grupo,:),1);
    for g=grupo'
        nombre=nombres{refs(g,1)};
        k=refs(g,2);
        P=voronoi.(nombre)(k).puntos;
        if refs(g,3)==1, P(1,:)=q; else, P(end,:)=q; end
        voronoi.(nombre)(k).puntos=P;
        usado(g)=true;
    end
end
end

%% ########################################################################

function voronoi = conectarBisectricesConArcoRecta( ...
    voronoi,obstaculos,vertices,aristas,radioRobot,tolConexion)
% Ajusta el nodo de transición entre:
%   - bisectriz Arista-Arista (verde), y
%   - curva Arco-Recta (cian).
%
% No conecta cualquier extremo cercano. Se exige:
%   1) distancia menor que tolConexion;
%   2) el pequeño puente queda en espacio libre;
%   3) el puente es compatible con la tangente de al menos una curva.
%
% De esta forma la parte central sigue siendo realmente Arista-Arista.

if isempty(voronoi.bisectrices) || isempty(voronoi.arcoRecta)
    return;
end

for i = 1:numel(voronoi.bisectrices)
    PB = voronoi.bisectrices(i).puntos;
    if size(PB,1)<2, continue; end

    for extremoB = 1:2
        if extremoB==1
            QB = PB(1,:);
            tB = PB(1,:) - PB(2,:);
        else
            QB = PB(end,:);
            tB = PB(end,:) - PB(end-1,:);
        end
        if norm(tB)<1e-12, continue; end
        tB = tB/norm(tB);

        mejorDist = inf;
        mejorJ = 0;
        mejorExtremo = 0;

        for j = 1:numel(voronoi.arcoRecta)
            PA = voronoi.arcoRecta(j).puntos;
            if size(PA,1)<2, continue; end

            extremosA = [PA(1,:); PA(end,:)];
            for extremoA = 1:2
                QA = extremosA(extremoA,:);
                d = norm(QA-QB);
                if d>=mejorDist || d>tolConexion
                    continue;
                end

                if extremoA==1
                    tA = PA(1,:) - PA(2,:);
                else
                    tA = PA(end,:) - PA(end-1,:);
                end
                if norm(tA)<1e-12, continue; end
                tA = tA/norm(tA);

                dirGap = QA-QB;
                if norm(dirGap)<1e-12
                    compatible = true;
                else
                    dirGap = dirGap/norm(dirGap);
                    compatible = abs(dot(dirGap,tB))>0.55 || ...
                                 abs(dot(dirGap,tA))>0.55;
                end
                if ~compatible
                    continue;
                end

                if ~segmentoLibre(QB,QA,obstaculos,vertices,aristas,radioRobot)
                    continue;
                end

                mejorDist = d;
                mejorJ = j;
                mejorExtremo = extremoA;
            end
        end

        if mejorJ==0
            continue;
        end

        PA = voronoi.arcoRecta(mejorJ).puntos;
        if mejorExtremo==1
            QA = PA(1,:);
        else
            QA = PA(end,:);
        end

        % Nodo común. El promedio evita desplazar toda la corrección hacia
        % una sola familia y mantiene el ajuste local.
        Qnodo = 0.5*(QB+QA);

        if extremoB==1
            PB(1,:) = Qnodo;
        else
            PB(end,:) = Qnodo;
        end

        if mejorExtremo==1
            PA(1,:) = Qnodo;
        else
            PA(end,:) = Qnodo;
        end

        voronoi.bisectrices(i).puntos = PB;
        voronoi.arcoRecta(mejorJ).puntos = PA;
    end
end
end

%% ########################################################################