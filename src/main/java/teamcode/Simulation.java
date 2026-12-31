/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

/**
 * This class describes the mechanisms of this robot for simulation: what each motor moves, its inertia, friction and
 * hard stops. It is not used on the real robot. The drive base is described by its robot info. A motor that is not
 * listed here spins freely.
 */
public final class Simulation
{
    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private Simulation()
    {
    }   //Simulation

    /**
     * This method adds the mechanisms of all subsystems to the simulation. It must be called before the subsystems
     * create their motors.
     */
    public static void addMechanisms()
    {
        // For each motor that moves something, call TrcSimulator.addMechanism with the name of the motor and what it
        // moves: TrcSimMechanism.createFlywheel, createRotary (turret), createElevator or createArm.
    }   //addMechanisms

}   //class Simulation
