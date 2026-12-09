% generarPuntoArista | relación geométrica Voronoi
function parabolas = generarPuntoArista( ...
    vertices, aristas, limites, nMuestras)

parabolas = struct( ...
    'tipo', {}, ...
    'vertice', {}, ...
    'arista', {}, ...
    'puntos', {} ...
);

contador = 0;

idsPunto = find(size(vertices,2)<5 | vertices(:,5)>0.5);
for kkV = 1:numel(idsPunto)
    iV = idsPunto(kkV);

    F = vertices(iV,2:3);
    idObsVertice = vertices(iV,4);

    for iA = 1:size(aristas,1)

        if false % La validacion determina la proximidad real
            continue;
        end

        A = obtenerVertice(vertices,aristas(iA,2));
        B = obtenerVertice(vertices,aristas(iA,3));

        curva = parabolaPuntoSegmento( ...
            F,A,B,limites,nMuestras);

        if size(curva,1)<2
            continue;
        end

        contador = contador+1;
        parabolas(contador).tipo = 'Punto-Arista';
        parabolas(contador).vertice = vertices(iV,1);
        parabolas(contador).arista = aristas(iA,1);
        parabolas(contador).puntos = curva;
    end
end

end


%% 线和线组织结果

function curva = parabolaPuntoSegmento( ...
    F,A,B,limites,nMuestras)

curva = zeros(0,2);

AB = B-A;
L = norm(AB);

if L<1e-12
    return;
end

u = AB/L;
n = [-u(2),u(1)];

Frel = F-A;
fx = dot(Frel,u);
fy = dot(Frel,n);

if abs(fy)<1e-10
    return;
end

s = linspace(0,L,nMuestras);

r = ((s-fx).^2+fy^2)/(2*fy);

X = A+s(:).*u+r(:).*n;

dentro = ...
    X(:,1)>=limites(1) & X(:,1)<=limites(2) & ...
    X(:,2)>=limites(3) & X(:,2)<=limites(4);

curva = X(dentro,:);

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