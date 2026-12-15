cmake_minimum_required(VERSION 3.8)
project(conversation_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SttPartial.msg"
  "msg/SttFinal.msg"
  "msg/LlmToken.msg"
  "msg/LlmFinal.msg"
  "msg/TtsStatus.msg"
  "msg/SessionState.msg"
  "msg/GuideState.msg"
  "srv/StartSession.srv"
  "srv/StopSession.srv"
  "srv/SpeakChunk.srv"
  "srv/StartGuide.srv"
  DEPENDENCIES builtin_interfaces action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
