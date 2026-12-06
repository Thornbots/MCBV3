#pragma once

class OdometryUnit
{
    public:
        OdometryUnit();
        
        // gets the actual encoder value x. doesn't change after relocalize
        virtual float getRawX() = 0;

        // gets the actual encoder value y. doesn't change after relocalize
        virtual float getRawY() = 0;


        virtual float getXVel() = 0;
        virtual float getYVel() = 0; 



    private:


};