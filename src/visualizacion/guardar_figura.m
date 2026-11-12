function guardar_figura(fig, ruta)
%GUARDAR_FIGURA Saves a figure as PNG.
%   Uses exportgraphics (R2020a+) and, if it does not exist, print. Forces
%   a redraw before saving so that a half-painted figure is not captured.
%   Note: if the screen is locked or asleep while saving, MATLAB may
%   produce a black image; in that case just run that scenario again
%   with the computer awake.
figure(fig);
% Hide the axes toolbar (otherwise it shows up in the image)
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
