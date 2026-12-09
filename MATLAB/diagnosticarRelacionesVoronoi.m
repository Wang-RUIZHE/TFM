function diagnosticarRelacionesVoronoi(voronoi,candidatos,obstaculos,limites,vertices)
% Seis familias: figura 1 = VALIDOS, figura 2 = CANDIDATOS.
% El numero es la cantidad de fragmentos/features, no necesariamente aristas topologicas.
campos = {'rectas','parabolas','bisectrices','puntoArco','arcoRecta','arcoArco'};
nombres = {'1 Punto-Punto','2 Punto-Recta','3 Recta-Recta', ...
           '4 Punto-Arco','5 Recta-Arco','6 Arco-Arco'};
colores = [0 .447 .741; .850 .325 .098; .466 .674 .188; ...
           .494 .184 .556; .301 .745 .933; .929 .694 .125];
nc=zeros(1,6); nv=zeros(1,6);
fprintf('\n========== LAS SEIS RELACIONES VORONOI ==========\n');
for k=1:6
    nc(k)=numel(candidatos.(campos{k}));
    nv(k)=numel(voronoi.(campos{k}));
    if nv(k)>0, estado='CON CURVAS VALIDAS'; else, estado='SIN CURVAS VALIDAS'; end
    fprintf('%-17s | candidatos=%4d | validos=%4d | %s\n', ...
        nombres{k},nc(k),nv(k),estado);
end
fprintf('TOTAL: %d candidatos, %d fragmentos validos, %d/6 familias con validos.\n', ...
    sum(nc),sum(nv),sum(nv>0));
if size(vertices,2)>=5
    V=vertices(vertices(:,5)>0.5,:);
    fprintf('Puntos generadores: %d (interiores: %d)\n',size(V,1),sum(V(:,4)>0));
end
fprintf('NOTA: 0 validos no demuestra que la funcion este mal.\n');
for modo=1:2
    if modo==1
        datos=voronoi; subtitulo='CURVAS VALIDAS';
    else
        datos=candidatos; subtitulo='CANDIDATOS SIN RECORTE';
    end
    figure('Name',['Voronoi - seis relaciones - ' subtitulo],'Color','w');
    for k=1:6
        subplot(2,3,k); hold on; axis equal; grid on; box on;
        xlim(limites(1:2)); ylim(limites(3:4));
        for j=1:numel(obstaculos)
            Q=obstaculos{j};
            if j==1
                plot([Q(:,1);Q(1,1)],[Q(:,2);Q(1,2)],'k-','LineWidth',1.1);
            else
                patch(Q(:,1),Q(:,2),[.90 .90 .90],'EdgeColor',[.35 .35 .35]);
            end
        end
        F=datos.(campos{k});
        for j=1:numel(F)
            if isfield(F,'puntos')
                Q=F(j).puntos;
                if isnumeric(Q) && size(Q,2)==2 && size(Q,1)>=2
                    plot(Q(:,1),Q(:,2),'-','Color',colores(k,:),'LineWidth',1.7);
                end
            end
        end
        title(sprintf('%s | %d',nombres{k},numel(F)),'Interpreter','none');
        xlabel('X (m)'); ylabel('Y (m)');
    end
    try
        sgtitle(['Voronoi: ' subtitulo]);
    catch
        % sgtitle no disponible en versiones antiguas.
    end
end
end