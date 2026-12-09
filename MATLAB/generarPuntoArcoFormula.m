% generarPuntoArcoFormula | relación geométrica Voronoi
function features = generarPuntoArcoFormula(puntos,arcos,limites,nGrid,maxPts)
% Versión rápida de la fórmula Punto-Arco del profesor.
% En lugar de evaluar cada pareja en todo el entorno, usa una malla local.
features=struct('tipo',{},'punto',{},'arco',{},'puntos',{});
contador=0;
for i=1:numel(puntos)
    P=puntos(i).P;
    for j=1:numel(arcos)
        % Se permiten relaciones del mismo obstaculo concavo
        C=arcos(j).centro; R=arcos(j).radio;

        % Región local alrededor de ambos generadores.
        D=norm(P-C);
        margen=max(0.45,0.55*D+2*R);
        caja=[min(P(1),C(1))-margen, max(P(1),C(1))+margen, ...
              min(P(2),C(2))-margen, max(P(2),C(2))+margen];
        caja=[max(caja(1),limites(1)), min(caja(2),limites(2)), ...
              max(caja(3),limites(3)), min(caja(4),limites(4))];
        if caja(2)<=caja(1) || caja(4)<=caja(3), continue; end

        [xg,yg]=meshgrid(linspace(caja(1),caja(2),nGrid), ...
                         linspace(caja(3),caja(4),nGrid));
        F=hypot(xg-C(1),yg-C(2))-R-hypot(xg-P(1),yg-P(2));
        curvas=extraerContornosCero(xg,yg,F);
        for q=1:numel(curvas)
            Q=curvas{q};
            if size(Q,1)<3, continue; end
            Q=remuestrearCurvaMaximo(Q,maxPts);
            contador=contador+1;
            features(contador).tipo='Punto-Arco';
            features(contador).punto=i;
            features(contador).arco=j;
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