function xycoordinate_grid = Real2Grid(xycoordiante_real)
    grid_size=5;
    xycoordinate_grid=floor(xycoordiante_real/grid_size)+1;
end

