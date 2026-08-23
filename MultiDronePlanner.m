classdef MultiDronePlanner < handle
    properties
        numDrones
        mainPath
        shape
        spacing
        dronePaths
    end

    methods
        % ============================
        % CONSTRUCTOR
        % ============================
        function obj = MultiDronePlanner(numDrones, mainPath, shape, spacing)
            obj.numDrones = numDrones;
            obj.mainPath = mainPath;
            obj.shape = shape;
            obj.spacing = spacing;
            obj.dronePaths = cell(numDrones,1);
        end

        % ============================
        % GENERATE PATHS
        % ============================
        function generatePaths(obj)
            RelPos = obj.QuadcopterFormation(obj.numDrones, obj.shape, obj.spacing);

            for i = 1:obj.numDrones
                obj.dronePaths{i} = [RelPos(i,:); obj.mainPath + RelPos(i,:)];
            end
        end

        % ============================
        % GET PATHS
        % ============================
        function paths = getPaths(obj)
            paths = obj.dronePaths;
        end

        % ============================
        % FORMATION FUNCTION
        % ============================
        function RelPos = QuadcopterFormation(obj, numDrones, shape, spacing)
        if numDrones==1
            RelPos=[0,0,0,0,0,0];
        else 
            minSpacing = 1;
            if spacing < minSpacing
                warning("Low spacing. It will be replaced with %.2f m.", minSpacing);
                spacing = minSpacing;
            end

            switch shape
                    case 'triangle'
                        if numDrones>=3
                            RelPos=obj.FormationTriangle(numDrones,spacing);
                        else
                            warning("Not enough drones for triangle");
                            RelPos=obj.FormationLine(numDrones,spacing);
                        end
    
                    case 'square'
                        if numDrones>=4
                            RelPos=obj.FormationSquare(numDrones,spacing);
                        else
                            warning("Not enough drones for square");
                            RelPos=obj.FormationLine(numDrones,spacing);
                        end

                    case 'circ'
                        RelPos=obj.FormationCircum(numDrones,spacing);

                    case 'V'
                        RelPos=obj.FormationV(numDrones,spacing);

                    otherwise
                        RelPos=obj.FormationLine(numDrones,spacing);
            end
        end
        end

        % ============================
        % FORMATION LINE
        % ============================
        function RelPos = FormationLine(obj, numDrones, spacing)
            geometricCenter=(numDrones+1)/2;
            RelPos=zeros(numDrones,6);
            for i=1:numDrones
                RelPos(i,:)=[(i-geometricCenter)*spacing,0,0,0,0,0];
            end
        end

        % ============================
        % FORMATION SQUARE
        % ============================
        function RelPos = FormationSquare(obj, numDrones, spacing)
            if numDrones == 4
                L=spacing/2;
                RelPos=[
                    -L, -L,0,0,0,0;
                    -L,  L,0,0,0,0;
                     L, -L,0,0,0,0;
                     L,  L,0,0,0,0
                ];
            else
                warning("Square only supports 4 drones");
                RelPos=obj.FormationLine(numDrones,spacing);
            end
        end

        % ============================
        % FORMATION TRIANGLE
        % ============================
        function RelPos = FormationTriangle(obj, numDrones, spacing)
            if numDrones == 3
                hTriangle=(sqrt(3)/2)*spacing;
                RelPos=[
                     hTriangle/3,        0         , 0,0,0,0;
                    -hTriangle/3, -spacing/2, 0,0,0,0;
                    -hTriangle/3,  spacing/2, 0,0,0,0
                ];
            else
                warning("Triangle only supports 3 drones");
                RelPos=obj.FormationLine(numDrones,spacing);
            end
        end

        % ============================
        % FORMATION CIRCUMFERENCE
        % ============================
        function RelPos = FormationCircum(obj, numDrones, spacing)
            RelPos=zeros(numDrones,6);
            angle=linspace(0,2*pi,numDrones+1);
            angle(end)=[];
            for i=1:numDrones
                x=spacing*cos(angle(i));
                y=spacing*sin(angle(i));
                RelPos(i,:)=[x,y,0,0,0,0];
            end
        end

        % ============================
        % FORMATION V
        % ============================
        function RelPos = FormationV(obj, numDrones, spacing)
            RelPos=zeros(numDrones,6);
            angle=30;
            left  = floor((numDrones-1)/2);
            right = ceil((numDrones-1)/2);
            idx = 2;
            for i = 1:left
                RelPos(idx,:) = [-i*spacing*cosd(angle), i*spacing*sind(angle),0,0,0,0];
                idx = idx + 1;
            end
            for i = 1:right
                RelPos(idx,:) = [-i*spacing*cosd(angle), -i*spacing*sind(angle),0,0,0,0];
                idx = idx + 1;
            end
        end

    end
end