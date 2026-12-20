CAD 3D Robot8 — ghi chu
=======================

Da copy tu may goc (C:\My_Projects) vao thu muc nay:

SolidWorks goc (Robot8):
  robot.SLDASM                 - tong lap (assembly)
  base_link.SLDPRT/.SLDASM     - than chinh (base)
  upper_link.SLDPRT            - thanh tren cua chan 4-bar
  lower_thigh_left/right.*     - dui duoi trai/phai
  shin.SLDPRT/.SLDASM          - ong chan (shin)
  wheel.SLDPRT, wheel2.SLDPRT  - banh xe

STL in 3D (thu muc stl_for_3d/):
  Body.STL, Box_PIN.STL, Header_body.STL, Leg_servo_left.STL,
  Right_leg_P1.STL, Right_leg_V5.STL, upper_link.STL (+.3mf, .SLDPRT),
  Wheel.STL, wheel2.STL (+.3mf), wheel3.STL
  (mot so file la STL in cua cac ban thiet ke truoc — kiem tra truoc khi in)

Mesh cho mo phong / URDF (ban da export tu SolidWorks):
  ../urdf_export/meshes/*.STL        (base_link, lower_thigh_L/R, shin_L/R,
                                      upper_link_L/R, wheel_L/R)
  ../../sim/models_xml/meshes/*.STL  (cung bo mesh dung cho MuJoCo)

Chua co / can ban tu bo sung neu muon day du hon
------------------------------------------------
- upper_link.SLDASM (thanh tren chi co .SLDPRT, khong co assembly rieng).
- File in 3D da "lam sach" cho phien ban moi (neu ban doi hinh dang): hien
  stl_for_3d/ co cac ban in cu; mesh chuan cua Robot8 la ../urdf_export/meshes.
- Thu vien chi tiet ngoai (o dia goc co nhung KHONG copy vi khong phai thiet ke Robot8):
  C:\My_Projects\Solid_lib\ (A4988, DS3225MG, ESP32-S3, NEMA14, bi F685ZZ...)
  C:\My_Projects\balancing_robot\ (ban thiet ke truoc cua Robot8)

Cach in 3D goi y: xem docs/01_build_hardware.md
