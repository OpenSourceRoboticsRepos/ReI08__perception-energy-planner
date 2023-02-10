%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% Map.m 
%%%
%%%  
%%%
%%%
%%%
%%% 2.10.2023 R.Takemura
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

classdef Map < handle
    
    properties
        map_x
        map_y
        map
    end
    
    methods
        function obj = Map(map_x, map_y, file_path)
            obj.map_x = map_x;
            obj.map_y = map_x;
            
            image = obj.load_image(file_path);
            obj.map = obj.gen_map(image);
        end
        
        function bwimage = load_image(obj, file_path)
            image = imread(file_path);
            grayimage = rgb2gray(image);
            bwimage = grayimage < 0.5;
        end
        
        function map = gen_map(obj, image)
            map = binaryOccupancyMap(image);
            show(map);  
            xlim([0 obj.map_x]);
            ylim([0 obj.map_y]);
        end
    end
end