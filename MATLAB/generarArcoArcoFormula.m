% generarArcoArcoFormula | relación geométrica Voronoi
function features = generarArcoArcoFormula(arcos,limites,nGrid,maxPts)
% Genera candidatos Arco-Arco mediante la ecuación de equidistancia:
%
%   | ||X-C1|| - R1 | - | ||X-C2|| - R2 | = 0
%
% La curva obtenida se recorta posteriormente comprobando:
%   1) que la proyección radial pertenece a ambos arcos finitos;
%   2) que ambos arcos son los generadores más próximos;
%   3) que el punto pertenece al espacio libre.
%
% Cuando R1=R2 y X está fuera de ambas circunferencias, esta ecuación se
% reduce a ||X-C1||=||X-C2||, es decir, la mediatriz de los centros.

features=struct('tipo',{},'arco1',{},'arco2',{},'puntos',{});
contador=0;

for i=1:numel(arcos)-1
    A1=arcos(i);

    for j=i+1:numel(arcos)
        A2=arcos(j);

        % No se genera Voronoi entre primitivas del mismo obstáculo.
        if A1.obs==A2.obs
            continue;
        end

        C1=A1.centro; C2=A2.centro;
        R1=A1.radio;  R2=A2.radio;
        D=norm(C2-C1);

        if D<1e-12 && abs(R1-R2)<1e-12
            continue;
        end

        margen=max(0.55,0.55*D+3*max(R1,R2));
        caja=[min(C1(1),C2(1))-margen, max(C1(1),C2(1))+margen, ...
              min(C1(2),C2(2))-margen, max(C1(2),C2(2))+margen];

        caja=[max(caja(1),limites(1)), min(caja(2),limites(2)), ...
              max(caja(3),limites(3)), min(caja(4),limites(4))];

        if caja(2)<=caja(1) || caja(4)<=caja(3)
            continue;
        end

        [xg,yg]=meshgrid(linspace(caja(1),caja(2),nGrid), ...
                         linspace(caja(3),caja(4),nGrid));

        d1=abs(hypot(xg-C1(1),yg-C1(2))-R1);
        d2=abs(hypot(xg-C2(1),yg-C2(2))-R2);
        F=d1-d2;

        curvas=extraerContornosCero(xg,yg,F);

        for q=1:numel(curvas)
            Q=curvas{q};

            if size(Q,1)<3
                continue;
            end

            Q=remuestrearCurvaMaximo(Q,maxPts);

            contador=contador+1;
            features(contador).tipo='Arco-Arco';
            features(contador).arco1=i;
            features(contador).arco2=j;
            features(contador).puntos=Q;
        end
    end
end
end

%% ########################################################################

function Q=remuestrearCurvaMaximo(P,maxPts)
% Reduce el número de puntos antes del recorte costoso de Voronoi.
if size(P,1)<=maxPts
    Q=P;
    return;
end
idx=unique(round(linspace(1,size(P,1),maxPts)));
Q=P(idx,:);
end

%% ########################################################################
function curvas=extraerContornosCero(xg,yg,F)
% Convierte la salida matricial de contourc en polilíneas independientes.
C=contourc(xg(1,:),yg(:,1),F,[0 0]);
curvas={}; k=1;
while k<size(C,2)
    n=C(2,k);
    if n<=0 || k+n>size(C,2), break; end
    P=C(:,k+1:k+n)';
    if all(isfinite(P(:))), curvas{end+1}=P; end %#ok<AGROW>
    k=k+n+1;
end
end

%% ########################################################################