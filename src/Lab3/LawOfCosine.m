function loc = LawOfCosine(val1, val2, val3)
%L
%    LOC =  FK_FUNCTION(VAL1,VAL2,VAL3)

%    This function returns all the right side of the law of cosine to find
%    the angle


    
    loc = ((val1^2) + (val2^2) -(val3^2) )/(2 * val1 * val2);

end