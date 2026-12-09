% generarArcoRectaFormula | relación geométrica Voronoi
function features = generarArcoRectaFormula(arcos,segmentos,limites,nGrid,maxPts)
% Fórmula analítica Arco-Recta del profesor, sin discretizar el arco.
% Se separa el valor absoluto en dos ramas firmadas:
%   rho-R = +(A*x+B*y+C)/||[A B]||
%   rho-R = -(A*x+B*y+C)/||[A B]||
% Esto evita cúspides artificiales y mejora la conexión con Recta-Recta.
features=struct('tipo',{},'arco',{},'segmento',{},'rama',{},'puntos',{});
contador=0;
for i=1:numel(arcos)
    Cc=arcos(i).centro; R=arcos(i).radio;
    for j=1:numel(segmentos)
        if arcos(i).obs==segmentos(j).obs, continue; end
        A0=segmentos(j).A; B0=segmentos(j).B;
        d=B0-A0;
        AA=d(2); BB=-d(1); CC=-(AA*A0(1)+BB*A0(2));
        den=hypot(AA,BB);
        if den<1e-12, continue; end

        centroSeg=0.5*(A0+B0);
        D=norm(Cc-centroSeg);
        margen=max(0.65,0.55*D+3*R);
        caja=[min([Cc(1),A0(1),B0(1)])-margen, ...
              max([Cc(1),A0(1),B0(1)])+margen, ...
              min([Cc(2),A0(2),B0(2)])-margen, ...
              max([Cc(2),A0(2),B0(2)])+margen];
        caja=[max(caja(1),limites(1)), min(caja(2),limites(2)), ...
              max(caja(3),limites(3)), min(caja(4),limites(4))];
        if caja(2)<=caja(1) || caja(4)<=caja(3), continue; end

        [xg,yg]=meshgrid(linspace(caja(1),caja(2),nGrid), ...
                         linspace(caja(3),caja(4),nGrid));
        rho=hypot(xg-Cc(1),yg-Cc(2));
        sDist=(AA*xg+BB*yg+CC)/den;

        for rama=[1 -1]
            F=rho-R-rama*sDist;
            curvas=extraerContornosCero(xg,yg,F);
            for q=1:numel(curvas)
                Q=curvas{q};
                if size(Q,1)<3, continue; end

                % La rama firmada solo es válida en el semiplano adecuado.
                sd=(AA*Q(:,1)+BB*Q(:,2)+CC)/den;
                ok=rama*sd>=-1e-8;
                trozos=separarSegmentos(Q,ok,3);
                for z=1:numel(trozos)
                    T=remuestrearCurvaMaximo(trozos{z},maxPts);
                    if size(T,1)<3, continue; end
                    contador=contador+1;
                    features(contador).tipo='Arco-Recta';
                    features(contador).arco=i;
                    features(contador).segmento=j;
                    features(contador).rama=rama;
                    features(contador).puntos=T;
                end
            end
        end
    end
end
end

%% ########################################################################

function segmentos = separarSegmentos( ...
    puntos,valido,minPuntosSegmento)

segmentos = {};
inicio = [];

for i = 1:numel(valido)

    if valido(i) && isempty(inicio)
        inicio = i;
    end

    esUltimo = i==numel(valido);
    termina = ~valido(i) || esUltimo;

    if termina && ~isempty(inicio)

        if valido(i)
            fin = i;
        else
            fin = i-1;
        end

        if fin-inicio+1>=minPuntosSegmento
            segmentos{end+1} = puntos(inicio:fin,:); %#ok<AGROW>
        end

        inicio = [];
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