// Dimensions en mm dans B ; exporter en mm, sans changement d'échelle.
// P09 : face arrière x=+4 ; deux axes usine côté -Y.
$fn=80;
yh=-84*cos(30);
module axial(y,z,r){ translate([2,y,z]) rotate([0,90,0]) cylinder(h=12,r=r); }
difference() {
 union() {
  translate([4,-118,-50]) cube([8,55,102]);
  translate([-198,-114,22]) cube([208,20,20]);
  translate([-280,-116,40]) cube([90,68,5]);
  translate([-280,-116,-15]) cube([90,5,60]);
  for(x=[-277,-201]) hull(){
    translate([x,-112,-8]) cube([4,2,2]);
    translate([x,-112,39]) cube([4,2,3]);
    translate([x,-56,39]) cube([4,2,3]);
  }
 }
 axial(yh,42,1.70);
 hull(){axial(yh,-42.4,1.70);axial(yh,-41.6,1.70);}
}
