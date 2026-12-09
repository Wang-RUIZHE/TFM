% generarPuntoPunto | relación geométrica Voronoi
function rectas = generarPuntoPunto(vertices, limites, nMuestras)

rectas = struct( ...
    'tipo', {}, ...
    'vertice1', {}, ...
    'vertice2', {}, ...
    'puntos', {} ...
);

contador = 0;

idsPunto = find(size(vertices,2)<5 | vertices(:,5)>0.5);
for ii = 1:numel(idsPunto)-1
    i = idsPunto(ii);
    for jj = ii+1:numel(idsPunto)
        j = idsPunto(jj);

        % Permitir pares de vertices de la misma frontera exterior.
        % Es una prueba de candidatos, NO garantiza aristas Voronoi validas.
        % Se mantiene la exclusion de puntos del mismo obstaculo interior.
        if false % Pares del mismo obstaculo permitidos
            continue;
        end

        P1 = vertices(i,2:3);
        P2 = vertices(j,2:3);

        extremos = mediatrizRecortada(P1,P2,limites);

        if isempty(extremos)
            continue;
        end

        puntos = muestrearSegmento(extremos(1,:),extremos(2,:),nMuestras);

        contador = contador+1;
        rectas(contador).tipo = 'Punto-Punto';
        rectas(contador).vertice1 = vertices(i,1);
        rectas(contador).vertice2 = vertices(j,1);
        rectas(contador).puntos = puntos;
    end
end

end


%% 点和线

function extremos = mediatrizRecortada(P1,P2,limites)

extremos = [];

d = P2-P1;

if norm(d)<1e-12
    return;
end

M = 0.5*(P1+P2);
dir = [-d(2),d(1)];

extremos = rectaDireccionRecortada(M,dir,limites);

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