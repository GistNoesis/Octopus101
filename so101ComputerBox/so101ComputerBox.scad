
W = 90;
L = 120;
H = 50;

R = 4;

esp32ypos = 40; //42 
usrtypos = -17; //-22
usrtyposoffset = 10;
dcypos = 15;  //0

dcjackypos = - 40;
dcjackzpos = 30;
rbrass=2.15;

e = 3;

module rounded_rect(sx, sy, r, center=false, xcenter=false, ycenter=false)
{
    translate([((center || xcenter) ? -sx/2 : 0),((center || ycenter) ? -sy/2 : 0)])
        translate([r, r])
            offset(r=r, $fn = 60) 
                square([sx-(2*r), sy-(2*r)]);
}


module DCDCMount()
{
translate([0,0,e+1])
cube([18,18,2],center=true);
    
}

module esp32Mount()
{
    mhx = 46;
    mhy = 24;
    for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
            translate([i*mhx/2,j*mhy/2,e-0.2])
            difference()
            {
            cylinder( h = 6, r1=2.5,r2=2,$fn=20);
             translate([0,0,-0.1])
            cylinder( h = 7, r=1,$fn=20);
            }
        }
    }
}

module urt2Mount()
{
     mhx = 29;
    mhy = 48;
    for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
            translate([i*mhx/2,j*mhy/2,e-0.2])
            difference()
            {
            cylinder( h = 4, r1=2.5,r2=2.5,$fn=20);
                translate([0,0,-0.1])
            cylinder( h = 6, r=1,$fn=20);
            }
        }
    }
    
}




module box()
{
/*
difference()
{
translate([-W/2,-L/2,0])
cube( [W,L,H]) ;

translate([-W/2+e,-L/2+e,e])
cube( [W-2*e,L-2*e,H]) ;
}
    */
    
 difference()
 {
 union()
 {
 linear_extrude(height=e)
 rounded_rect(W,L+30,R,center=true);
    
difference()
{
linear_extrude(height=H)
rounded_rect(W,L,R,xcenter=true,ycenter=true);


translate([-W/2+e,-L/2+e,e])
cube( [W-2*e,L-2*e,H]) ;
}

  rangle=R;
  for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
                translate( [i*(W/2-rangle),j*(L/2-rangle),H-10])
                {
                cylinder( h =10, r=rangle,$fn=30);
                translate([0,0,-rangle])
                cylinder( h =rangle, r1=0,r2=rangle,$fn=30);
                }
        }
    }
}
union()
{
      rangle=R;

    for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
                translate( [i*(W/2-rangle),j*(L/2-rangle),H-12])
                {
                cylinder( h =13, r=rbrass,$fn=30);

                }
        }
    }
    
    translate([W/2,usrtypos+usrtyposoffset,10])
    rotate([0,90,0])
    translate([0,0,-5])
    linear_extrude( height = 10)
    rounded_rect( 8,22,2,center=true);
 
    translate([W/2,esp32ypos,7.1])
    rotate([0,90,0])
    translate([0,0,-5])
    linear_extrude( height = 10)
    rounded_rect( 8,13,2,center=true);
    
        translate([W/2,dcjackypos,dcjackzpos])
    rotate([0,90,0])
    translate([0,0,-8])

    cylinder( r=6,h=20,center=true);
    
        for (i = [-1:1:1] )
    {
        for( j = [-1:2:1] )
        {
    translate([i*(W/2 - 10 ) ,j*(L/2 + 7.5 ),-5])
    cylinder( h =10,r=2.5,$fn=30);
        }
    }
}

}


translate([14,esp32ypos,0])
esp32Mount();

translate([23,usrtypos,0])
urt2Mount();

translate([-28,dcypos,0])
DCDCMount();
}


box();

module lid()
{
    rangle= R;
    difference()
    {
    union()
    {
    difference()
    {
    linear_extrude(height=5)
    rounded_rect(W,L,R,center=true);
    translate([0,0,0-e])
    cube([W-2*e,L-2*e,10],center=true);
    }
      for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
                translate( [i*(W/2-rangle),j*(L/2-rangle),0])
                {
                cylinder( h =5, r=rangle,$fn=30);
                }
        }
    }
    }
    union()
    {
        
          for (i = [-1:2:1] )
    {
        for( j = [-1:2:1] )
        {
                translate( [i*(W/2-rangle),j*(L/2-rangle),2])
                {
                cylinder( h =5, r=3.0,$fn=30);
                }
                translate( [i*(W/2-rangle),j*(L/2-rangle),-1])
                {
                cylinder( h =5, r=1.5,$fn=30);
                }
        }
    }
    
    translate([-W/2+30,-L/2+30,0])
     cylinder( h =10, r=23/2,$fn=200);
    
        
    }
    
}
};

translate([0,0,H +10 ])
lid();


