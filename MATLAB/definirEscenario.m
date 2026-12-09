function obstaculos = definirEscenario(id)
% Obstaculo 1 = contorno exterior. Los demas pueden ser convexos o concavos.
switch id
 case 1 % Caso original: comparacion de regresion
  obstaculos = { [2 2;6 2;6 5;2 5]; ...
    [3 3;4 3;4 4.2;3 4.2]; ...
    [4.45 2.35;5.2 2.35;5.2 2.95;4.45 2.95]; ...
    [4.35 3.65;5.1 4.2;4.3 4.55] };
 case 2 % Caso de estudio: tres poligonos convexos separados, radios y lados
  obstaculos = { [0 0;10 0;10 8;0 8]; ...
    [2.0 2.0;3.2 2.0;3.2 3.6;2.0 3.6]; ...
    [5.0 1.8;6.6 1.8;6.6 3.2;5.0 3.2]; ...
    [4.3 5.0;5.8 5.0;5.2 6.5] };
 case 3 % Entorno integrado: concavidades y esquinas redondeadas
  obstaculos = { [0 0;10 0;10 8;0 8]; ...
    [1.5 1.6;3.6 1.6;3.6 2.3;2.3 2.3;2.3 4.2;1.5 4.2]; ...
    [6.1 3.8;8.5 3.8;8.5 6.1;7.7 6.1;7.7 4.7;6.1 4.7]; ...
    [4.5 1.2;5.3 1.2;5.3 2.0;4.5 2.0]; ...
    [4.0 5.5;5.0 5.5;4.5 6.6] };
 case 4 % Tres obstaculos: triangulo, rectangulo, circulo
  % Contorno exterior rectangular: 10 x 8 m.
  exterior = [0 0;10 0;10 8;0 8];
  % O1: triangulo convexo, separado de los otros obstaculos.
  triangulo = [1.6 5.65;4.05 5.35;2.45 3.65];
  % O2: rectangulo (4 lados + 4 arcos tras la expansion).
  rectangulo = [6.3 4.9;8.65 4.9;8.65 6.65;6.3 6.65];
  % O3: la frontera circular se representa analiticamente en configurarEntorno.
  % Los 96 puntos SOLO se usan para colision y visualizacion (proxy).
  theta = (0:95)'*2*pi/96;
  circulo = [5.35+0.83*cos(theta),2.05+0.83*sin(theta)];
  obstaculos = {exterior; triangulo; rectangulo; circulo};
 case 5 % Diagnostico de puntos: dos obstaculos concavos, rectangulo y circulo
  % Frontera exterior de 10 x 8 m.
  exterior = [0 0;10 0;10 8;0 8];
  % Poligonos simples CCW. Las esquinas concavas conservan generadores Punto.
  eleIzquierda = [1.4 1.7;3.7 1.7;3.7 2.35;2.15 2.35;2.15 4.35;1.4 4.35];
  eleDerecha = [6.1 3.2;8.5 3.2;8.5 5.7;7.75 5.7;7.75 3.95;6.1 3.95];
  rectangulo = [4.15 5.45;5.35 5.45;5.35 6.45;4.15 6.45];
  % El circulo debe ser el ULTIMO obstaculo: configurarEntorno
  % identifica su representacion analitica mediante esCirculoProxy.
  theta = (0:95)'*2*pi/96;
  circulo = [5.05+0.65*cos(theta),1.75+0.65*sin(theta)];
  obstaculos = {exterior; eleIzquierda; eleDerecha; rectangulo; circulo};
 otherwise
  error('Escenario desconocido: %d',id);
end
end