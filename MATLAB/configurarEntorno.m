function E = configurarEntorno(obstaculosOriginales,radioRobot,nPuntosArco)
% Modelo de espacio de configuraciones y primitivas analiticas.
obstaculos = expandirEntornoGeneral(obstaculosOriginales,radioRobot,nPuntosArco);
% Un circulo muestreado es SOLO un proxy para colision.
% Su frontera expandida exacta es otro circulo, de radio R+radioRobot.
if esCirculoProxy(obstaculosOriginales{end})
 C=mean(obstaculosOriginales{end},1);
 R=mean(vecnorm(obstaculosOriginales{end}-C,2,2));
 ang=linspace(0,2*pi,257)';ang(end)=[];
 obstaculos{end}=C+(R+radioRobot)*[cos(ang),sin(ang)];
end
radioColision = 0; % Evitar doble inflacion.
[segmentosExpandidos,arcosExpandidos,~] = construirPrimitivasExpandidas(obstaculosOriginales,radioRobot);
if esCirculoProxy(obstaculosOriginales{end})
 obsCirculo=numel(obstaculosOriginales)-1;
 segmentosExpandidos=segmentosExpandidos([segmentosExpandidos.obs]~=obsCirculo);
 arcosExpandidos=arcosExpandidos([arcosExpandidos.obs]~=obsCirculo);
 C=mean(obstaculosOriginales{end},1);
 R=mean(vecnorm(obstaculosOriginales{end}-C,2,2));
 idNuevo=numel(arcosExpandidos)+1;
 arcosExpandidos(end+1)=struct('id',idNuevo,'obs',obsCirculo, ...
    'centro',C,'radio',R+radioRobot,'theta1',0,'theta2',2*pi,'sentido',1);
end
[vertices,aristas] = construirGeometriaExacta(segmentosExpandidos);
puntosFormula = construirPuntosGeneradores(vertices);
E = struct('obstaculosOriginales',{obstaculosOriginales},'obstaculos',{obstaculos}, ...
 'segmentosExpandidos',segmentosExpandidos,'arcosExpandidos',arcosExpandidos, ...
 'vertices',vertices,'aristas',aristas,'puntosFormula',puntosFormula,'radioColision',radioColision);
end


function [vertices,aristas] = construirGeometriaExacta(segmentos)
% Construye la geometría de rectas a partir de los segmentos analíticos.
% Columna 5 de vertices: 1 = punto generador real, 0 = solo extremo de segmento.
% En el entorno expandido, las esquinas internas redondeadas son arcos, por
% lo que sus extremos no deben generar Punto-Punto ni Punto-Arista.

tol = 1e-10;
vertices = zeros(0,5); % [id x y obs esGeneradorPunto]
aristas = zeros(0,4);  % [id idA idB obs]

for i=1:numel(segmentos)
    S=segmentos(i);
    [vertices,idA]=buscarOCrearVerticeExacto(vertices,S.A,S.obs,(S.obs==0 || S.puntoA),tol);
    [vertices,idB]=buscarOCrearVerticeExacto(vertices,S.B,S.obs,(S.obs==0 || S.puntoB),tol);
    aristas(end+1,:)=[S.id idA idB S.obs]; %#ok<AGROW>
end
end

%% ########################################################################

function [vertices,id] = buscarOCrearVerticeExacto(vertices,P,obs,esGenerador,tol)
if isempty(vertices)
    id=1;
    vertices=[id P obs double(esGenerador)];
    return;
end
d=sqrt(sum((vertices(:,2:3)-P).^2,2));
[dmin,k]=min(d);
if dmin<=tol
    id=vertices(k,1);
    vertices(k,5)=max(vertices(k,5),double(esGenerador));
else
    id=size(vertices,1)+1;
    vertices(end+1,:)=[id P obs double(esGenerador)];
end
end

%% ########################################################################

function puntos = construirPuntosGeneradores(vertices)
idx = vertices(:,5)>0.5;
V = vertices(idx,:);
puntos = struct('id',{},'obs',{},'P',{});
for i=1:size(V,1)
    puntos(i)=struct('id',V(i,1),'obs',V(i,4),'P',V(i,2:3));
end
end

%% #障碍物转化成为顶点和边Expansión de obstáculos.

function obstaculosExpandidos = expandirEntornoGeneral(obstaculos,radio,nPuntosArco)
obstaculosExpandidos = cell(size(obstaculos));
obstaculosExpandidos{1} = offsetPoligonoPorInterseccion(obstaculos{1},radio,true);
for i=2:numel(obstaculos)
    [~,~,Poff] = offsetInternoGeneral(obstaculos{i},radio,nPuntosArco);
    obstaculosExpandidos{i} = Poff;
end
end

%% ########################################################################

function Poff = offsetPoligonoPorInterseccion(P,radio,haciaInterior)
% Offset de un polígono convexo mediante intersección de rectas paralelas.

n = size(P,1);
orientacion = sign(areaFirmadaPoligono(P));
if orientacion==0
    error('Polígono degenerado.');
end

puntosLinea = zeros(n,2);
direcciones = zeros(n,2);

for i = 1:n
    j = mod(i,n)+1;
    A = P(i,:);
    B = P(j,:);
    d = B-A;
    d = d/norm(d);

    if orientacion>0
        nExterior = [d(2),-d(1)];
    else
        nExterior = [-d(2),d(1)];
    end

    if haciaInterior
        normalOffset = -nExterior;
    else
        normalOffset = nExterior;
    end

    puntosLinea(i,:) = A + radio*normalOffset;
    direcciones(i,:) = d;
end

Poff = zeros(n,2);
for i = 1:n
    iPrev = mod(i-2,n)+1;
    [Q,valido] = interseccionDosRectas( ...
        puntosLinea(iPrev,:),direcciones(iPrev,:), ...
        puntosLinea(i,:),direcciones(i,:));
    if ~valido
        error('No se pudo calcular el offset de la frontera exterior.');
    end
    Poff(i,:) = Q;
end
end

%% ########################################################################

function Poff = offsetConvexoRedondeado(P,radio,nPuntosArco)
% Dilata un polígono convexo. Cada vértice genera un arco circular de radio.

n = size(P,1);
orientacion = sign(areaFirmadaPoligono(P));
if orientacion==0
    error('Polígono degenerado.');
end

normales = zeros(n,2);
for i = 1:n
    j = mod(i,n)+1;
    d = P(j,:)-P(i,:);
    d = d/norm(d);
    if orientacion>0
        normales(i,:) = [d(2),-d(1)];
    else
        normales(i,:) = [-d(2),d(1)];
    end
end

Poff = zeros(0,2);
for i = 1:n
    iPrev = mod(i-2,n)+1;
    V = P(i,:);
    n1 = normales(iPrev,:);
    n2 = normales(i,:);

    theta1 = atan2(n1(2),n1(1));
    theta2 = atan2(n2(2),n2(1));

    if orientacion>0
        % Recorrido antihorario de la frontera expandida.
        while theta2<=theta1
            theta2 = theta2 + 2*pi;
        end
    else
        while theta2>=theta1
            theta2 = theta2 - 2*pi;
        end
    end

    theta = linspace(theta1,theta2,nPuntosArco+1)';
    arco = V + radio*[cos(theta),sin(theta)];

    if ~isempty(Poff)
        arco = arco(2:end,:);
    end
    Poff = [Poff;arco]; %#ok<AGROW>
end
end

%% ########################################################################

function A = areaFirmadaPoligono(P)
P2 = P([2:end 1],:);
A = 0.5*sum(P(:,1).*P2(:,2)-P2(:,1).*P(:,2));
end

%% ########################################################################

function [Q,valido] = interseccionDosRectas(P1,d1,P2,d2)
den = d1(1)*d2(2)-d1(2)*d2(1);
if abs(den)<1e-12
    Q = [NaN NaN];
    valido = false;
    return;
end
v = P2-P1;
t = (v(1)*d2(2)-v(2)*d2(1))/den;
Q = P1+t*d1;
valido = true;
end

%% ########################################################################

function [segmentos,arcos,puntos] = construirPrimitivasExpandidas(obstaculos,radio)
segmentos = struct('id',{},'obs',{},'A',{},'B',{},'puntoA',{},'puntoB',{});
arcos = struct('id',{},'obs',{},'centro',{},'radio',{},'theta1',{},'theta2',{},'sentido',{});
puntos = struct('id',{},'obs',{},'P',{});
idS=0; idA=0;
Pext=offsetPoligonoPorInterseccion(obstaculos{1},radio,true);
for k=1:size(Pext,1)
    j=mod(k,size(Pext,1))+1; idS=idS+1;
    segmentos(idS)=struct('id',idS,'obs',0,'A',Pext(k,:),'B',Pext(j,:), ...
        'puntoA',true,'puntoB',true);
end
for io=2:numel(obstaculos)
    [ss,aa,~]=offsetInternoGeneral(obstaculos{io},radio,24);
    for k=1:numel(ss)
        idS=idS+1;
        segmentos(idS)=struct('id',idS,'obs',io-1,'A',ss(k).A,'B',ss(k).B, ...
            'puntoA',ss(k).puntoA,'puntoB',ss(k).puntoB);
    end
    for k=1:numel(aa)
        idA=idA+1;
        arcos(idA)=struct('id',idA,'obs',io-1,'centro',aa(k).centro, ...
            'radio',radio,'theta1',aa(k).theta1,'theta2',aa(k).theta2,'sentido',aa(k).sentido);
    end
end
end

function [segmentos,arcos,Poff] = offsetInternoGeneral(P,r,nArc)
% Poligonos simples CCW: convexos -> arcos; concavos -> puntos afilados.
if areaFirmadaPoligono(P)<0, P=flipud(P); end
n=size(P,1); d=zeros(n,2); normal=zeros(n,2); cruz=zeros(n,1);
for k=1:n
    j=mod(k,n)+1;
    v=P(j,:)-P(k,:); d(k,:)=v/norm(v);
    normal(k,:)=[d(k,2),-d(k,1)];
end
for k=1:n
    prev=mod(k-2,n)+1;
    cruz(k)=d(prev,1)*d(k,2)-d(prev,2)*d(k,1);
end
ini=zeros(n,2); fin=zeros(n,2);
arcP=cell(n,1); arcos=struct('centro',{},'theta1',{},'theta2',{},'sentido',{});
for k=1:n
    prev=mod(k-2,n)+1;
    if cruz(k)>1e-9
        fin(prev,:)=P(k,:)+r*normal(prev,:);
        ini(k,:)=P(k,:)+r*normal(k,:);
        t1=atan2(normal(prev,2),normal(prev,1));
        t2=atan2(normal(k,2),normal(k,1));
        while t2<=t1, t2=t2+2*pi; end
        arcos(end+1)=struct('centro',P(k,:),'theta1',t1,'theta2',t2,'sentido',1);
        t=linspace(t1,t2,nArc+1)';
        arcP{k}=P(k,:)+r*[cos(t),sin(t)];
    elseif cruz(k)<-1e-9
        [Q,ok]=interseccionDosRectas(P(k,:)+r*normal(prev,:),d(prev,:), ...
            P(k,:)+r*normal(k,:),d(k,:));
        if ~ok, error('Offset degenerado'); end
        fin(prev,:)=Q; ini(k,:)=Q;
    else
        Q=P(k,:)+r*normal(k,:);
        fin(prev,:)=Q; ini(k,:)=Q;
    end
end
segmentos=struct('A',{},'B',{},'puntoA',{},'puntoB',{});
Poff=zeros(0,2);
for k=1:n
    j=mod(k,n)+1;
    segmentos(end+1)=struct('A',ini(k,:),'B',fin(k,:), ...
        'puntoA',cruz(k)<-1e-9,'puntoB',cruz(j)<-1e-9);
    Poff=[Poff;ini(k,:);fin(k,:)];
    if ~isempty(arcP{j})
        T=arcP{j}; Poff=[Poff;T(2:end-1,:)];
    end
end
end

function tf=esCirculoProxy(P)
% Deteccion restringida a poligonos regulares con >=32 muestras.
tf=false;
if size(P,1)<32, return; end
C=mean(P,1); rr=sqrt(sum((P-C).^2,2));
tf=max(abs(rr-mean(rr)))<1e-7 && mean(rr)>0;
end