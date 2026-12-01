cmake_minimum_required(VERSION 3.8)
project(ika_sim)

find_package(ament_cmake REQUIRED)

# Bu paket C++ kodu derlemiyor; sadece dosyaları (dünya, launch, model...)
# install/share/ika_sim/ altına koyuyor ki ROS onları paket adıyla bulabilsin.
install(DIRECTORY worlds launch urdf config meshes scripts media
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
