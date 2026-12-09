% generarAristaArista | relación geométrica Voronoi
function bisectrices = generarAristaArista( ...
    vertices, aristas, limites, nMuestras)
% Genera los lugares geométricos equidistantes de dos rectas soporte.
%
% Casos:
%   1) Rectas paralelas:
%        una recta media paralela a ambas.
%
%   2) Rectas no paralelas:
%        dos bisectrices angulares.
%
% El recorte posterior comprobará que la proyección cae en ambas aristas.

bisectrices = struct( ...
    'tipo', {}, ...
    'arista1', {}, ...
    'arista2', {}, ...
    'rama', {}, ...
    'puntos', {} ...
);

contador = 0;

for i = 1:size(aristas,1)-1
    for j = i+1:size(aristas,1)

        if aristas(i,4) == aristas(j,4)
            continue;
        end

        A1 = obtenerVertice(vertices,aristas(i,2));
        B1 = obtenerVertice(vertices,aristas(i,3));
        A2 = obtenerVertice(vertices,aristas(j,2));
        B2 = obtenerVertice(vertices,aristas(j,3));

        ramas = bisectricesRectasSoporte( ...
            A1,B1,A2,B2,limites,nMuestras);

        for r = 1:numel(ramas)

            if size(ramas{r},1)<2
                continue;
            end

            contador = contador+1;
            bisectrices(contador).tipo = 'Arista-Arista';
            bisectrices(contador).arista1 = aristas(i,1);
            bisectrices(contador).arista2 = aristas(j,1);
            bisectrices(contador).rama = r;
            bisectrices(contador).puntos = ramas{r};
        end
    end
end

end


%% 计算候选函数

function ramas = bisectricesRectasSoporte( ...
    A1,B1,A2,B2,limites,nMuestras)

ramas = {};

u1 = B1-A1;
u2 = B2-A2;

L1 = norm(u1);
L2 = norm(u2);

if L1<1e-12 || L2<1e-12
    return;
end

u1 = u1/L1;
u2 = u2/L2;

% Normales unitarias a las rectas.
n1 = [-u1(2),u1(1)];
n2 = [-u2(2),u2(1)];

% Ecuaciones normalizadas:
% n1*x + c1 = 0
% n2*x + c2 = 0
c1 = -dot(n1,A1);
c2 = -dot(n2,A2);

detN = n1(1)*n2(2)-n1(2)*n2(1);

if abs(detN)<1e-10
    % Rectas paralelas.
    % Orientar las normales en el mismo sentido.
    if dot(n1,n2)<0
        n2 = -n2;
        c2 = -c2;
    end

    nMed = n1;
    cMed = 0.5*(c1+c2);

    % Punto de la recta media.
    P0 = -cMed*nMed;
    dir = [-nMed(2),nMed(1)];

    extremos = rectaDireccionRecortada(P0,dir,limites);

    if ~isempty(extremos)
        ramas{1} = muestrearSegmento( ...
            extremos(1,:),extremos(2,:),nMuestras);
    end

else
    % Rectas no paralelas:
    % las bisectrices satisfacen
    %     n1*x+c1 = +(n2*x+c2)
    %     n1*x+c1 = -(n2*x+c2)

    signos = [1,-1];

    for k = 1:2

        s = signos(k);

        nB = n1-s*n2;
        cB = c1-s*c2;

        if norm(nB)<1e-12
            continue;
        end

        % Punto sobre la bisectriz.
        P0 = -cB*nB/dot(nB,nB);
        dir = [-nB(2),nB(1)];

        extremos = rectaDireccionRecortada(P0,dir,limites);

        if ~isempty(extremos)
            ramas{end+1} = muestrearSegmento( ...
                extremos(1,:),extremos(2,:),nMuestras); %#ok<AGROW>
        end
    end
end

end


%% ########################################################################
function extremos = rectaDireccionRecortada(P0,dir,limites)

extremos = [];

if norm(dir)<1e-12
    return;
end

dir = dir/norm(dir);

longitud = 5*hypot( ...
    limites(2)-limites(1), ...
    limites(4)-limites(3));

Q1 = P0-longitud*dir;
Q2 = P0+longitud*dir;

extremos = recortarSegmentoCaja(Q1,Q2,limites);

end


%% ########################################################################
function puntos = muestrearSegmento(P1,P2,nMuestras)

t = linspace(0,1,nMuestras)';
puntos = P1+t.*(P2-P1);

end


%% ########################################################################
function segmento = recortarSegmentoCaja(P1,P2,limites)

xmin = limites(1);
xmax = limites(2);
ymin = limites(3);
ymax = limites(4);

dx = P2(1)-P1(1);
dy = P2(2)-P1(2);

p = [-dx,dx,-dy,dy];
q = [P1(1)-xmin,xmax-P1(1),P1(2)-ymin,ymax-P1(2)];

u1 = 0;
u2 = 1;

for k = 1:4

    if abs(p(k))<1e-12

        if q(k)<0
            segmento = [];
            return;
        end

    else

        r = q(k)/p(k);

        if p(k)<0
            u1 = max(u1,r);
        else
            u2 = min(u2,r);
        end
    end
end

if u1>u2
    segmento = [];
    return;
end

segmento = [
    P1+u1*[dx dy];
    P1+u2*[dx dy]
];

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