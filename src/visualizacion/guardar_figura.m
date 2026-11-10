function guardar_figura(fig, ruta)
%GUARDAR_FIGURA Guarda una figura como PNG.
%   Usa exportgraphics (R2020a+) y, si no existe, print. Fuerza el
%   dibujado antes de guardar para no capturar una figura a medio pintar.
%   Nota: si la pantalla esta bloqueada o en reposo mientras se guarda,
%   MATLAB puede generar una imagen en negro; en ese caso basta con volver
%   a ejecutar ese escenario con el ordenador activo.
figure(fig);
% Oculta la barra de herramientas de los ejes (si no, sale en la imagen)
ejes = findall(fig, 'Type', 'axes');
for i = 1:numel(ejes)
    try, ejes(i).Toolbar.Visible = 'off'; catch, end
end
drawnow;
try
    exportgraphics(fig, ruta, 'Resolution', 150);
catch
    print(fig, ruta, '-dpng', '-r150');
end
end
