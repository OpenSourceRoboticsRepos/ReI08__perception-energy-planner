classdef binaryOccupancyMap < handle
  % Open stand-in for the Navigation Toolbox class, limited to what Map.m and
  % UAVSpec.m use: construction from a logical matrix, show, checkOccupancy.
  % Row 1 of the matrix is the top of the map (largest y), as in MATLAB.
  properties
    Resolution = 1;
    GridSize = [0 0];
    Occ = false (0, 0);
  end
  methods
    function obj = binaryOccupancyMap (p, resolution)
      obj.Occ = logical (p);
      obj.Resolution = resolution;
      obj.GridSize = size (obj.Occ);
    end
    function val = checkOccupancy (obj, xy)
      % 1 occupied, 0 free, -1 outside the map
      col = max (ceil (xy(:,1) * obj.Resolution), 1);
      row = obj.GridSize(1) + 1 - max (ceil (xy(:,2) * obj.Resolution), 1);
      val = -ones (rows (xy), 1);
      in = xy(:,1) >= 0 & xy(:,2) >= 0 & row >= 1 & col <= obj.GridSize(2);
      val(in) = obj.Occ(sub2ind (obj.GridSize, row(in), col(in)));
    end
    function show (obj)
      ext = obj.GridSize / obj.Resolution;
      imagesc ([0.5, ext(2) - 0.5], [0.5, ext(1) - 0.5], flipud (! obj.Occ));
      set (gca (), "ydir", "normal");
      colormap (gca (), gray (2));
    end
  end
end
