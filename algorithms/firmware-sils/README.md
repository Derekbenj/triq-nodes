# firmware-sils

Nothing is here yet. This is where a flight controller's firmware will run as a triq node,
software in the loop: it will hear what a controller asks for, and send each rotor's throttle.

A multirotor body takes either. A controller's `wrench` goes straight to the body, which
shares it out among its rotors, so a stack flies with no firmware node at all. A firmware
node put between them hears that `wrench` and drives the body's `rotors` instead.
