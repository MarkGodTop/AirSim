;; Auto-generated. Do not edit!


(when (boundp 'airsim_ros_pkgs::AngleRateThrottle)
  (if (not (find-package "AIRSIM_ROS_PKGS"))
    (make-package "AIRSIM_ROS_PKGS"))
  (shadow 'AngleRateThrottle (find-package "AIRSIM_ROS_PKGS")))
(unless (find-package "AIRSIM_ROS_PKGS::ANGLERATETHROTTLE")
  (make-package "AIRSIM_ROS_PKGS::ANGLERATETHROTTLE"))

(in-package "ROS")
;;//! \htmlinclude AngleRateThrottle.msg.html


(defclass airsim_ros_pkgs::AngleRateThrottle
  :super ros::object
  :slots (_rollRate _pitchRate _yawRate _throttle ))

(defmethod airsim_ros_pkgs::AngleRateThrottle
  (:init
   (&key
    ((:rollRate __rollRate) 0.0)
    ((:pitchRate __pitchRate) 0.0)
    ((:yawRate __yawRate) 0.0)
    ((:throttle __throttle) 0.0)
    )
   (send-super :init)
   (setq _rollRate (float __rollRate))
   (setq _pitchRate (float __pitchRate))
   (setq _yawRate (float __yawRate))
   (setq _throttle (float __throttle))
   self)
  (:rollRate
   (&optional __rollRate)
   (if __rollRate (setq _rollRate __rollRate)) _rollRate)
  (:pitchRate
   (&optional __pitchRate)
   (if __pitchRate (setq _pitchRate __pitchRate)) _pitchRate)
  (:yawRate
   (&optional __yawRate)
   (if __yawRate (setq _yawRate __yawRate)) _yawRate)
  (:throttle
   (&optional __throttle)
   (if __throttle (setq _throttle __throttle)) _throttle)
  (:serialization-length
   ()
   (+
    ;; float64 _rollRate
    8
    ;; float64 _pitchRate
    8
    ;; float64 _yawRate
    8
    ;; float64 _throttle
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float64 _rollRate
       (sys::poke _rollRate (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _pitchRate
       (sys::poke _pitchRate (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _yawRate
       (sys::poke _yawRate (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64 _throttle
       (sys::poke _throttle (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float64 _rollRate
     (setq _rollRate (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _pitchRate
     (setq _pitchRate (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _yawRate
     (setq _yawRate (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64 _throttle
     (setq _throttle (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;;
   self)
  )

(setf (get airsim_ros_pkgs::AngleRateThrottle :md5sum-) "93bb283398a326cfc4d5e3c6a992ff87")
(setf (get airsim_ros_pkgs::AngleRateThrottle :datatype-) "airsim_ros_pkgs/AngleRateThrottle")
(setf (get airsim_ros_pkgs::AngleRateThrottle :definition-)
      "float64 rollRate
float64 pitchRate
float64 yawRate
float64 throttle

")



(provide :airsim_ros_pkgs/AngleRateThrottle "93bb283398a326cfc4d5e3c6a992ff87")


