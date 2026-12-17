% INICIAR  Ejecutar una vez al abrir MATLAB: anade Apolo y las carpetas del proyecto al path.
rutaApolo = 'C:\Users\Usuarie\Desktop\Apolo\Matlab';   % cada uno pone la suya
raiz = fileparts(mfilename('fullpath'));
addpath(rutaApolo, fullfile(raiz,'localizacion'), fullfile(raiz,'demostrador'));