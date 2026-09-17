#include <ros/ros.h>
#include <serial/serial.h>
#include <iostream>
#include <math.h>
#include <sensor_msgs/Imu.h>
//https://www.cnblogs.com/Braveliu/p/12219521.html
//用在C与C++混合编写的代码中，意为：如果是在C++下编译的
#ifdef __cplusplus 
extern "C"{     //指示编译器大括号内这部分代码按C语言（而不是C++）的方式进行编译
                //https://www.cnblogs.com/xiangtingshen/p/10980055.html
#endif

// Serial port and baud configurable via ROS params
// (defaults to /dev/ttyUSB1 if not set on param server)
#define LEN			 32
#define BUF_SIZE     (32)

#ifdef __cplusplus
}
#endif
double ZByte2Double(uint8_t TT[],int i)
{
	long dataALL;
	double res;
	dataALL=(long)((int)( TT[i] + (TT[i+1]<<8) + (TT[i+2]<<16) + (TT[i+3]<<24) )); 
	res=(double)(dataALL);
	return res;
}

int main(int argc, char** argv)
{
	int rev = 0;
    //初始化节点
	ros::init(argc, argv, "serial_mems");
    //声明节点句柄
	ros::NodeHandle n;
	ros::NodeHandle private_nh("~");
	double gyro_Weight=pow(2,-33);
	double acc_Weight=0.3048*pow(2,-27);
    //声明串口对象
	serial::Serial sp;

	// --- Configurable parameters (was hardcoded) ---
	std::string serial_port;
	int serial_baud;
	private_nh.param<std::string>("port", serial_port, "/dev/ttyUSB1");
	private_nh.param<int>("baud", serial_baud, 115200);

	ros::Publisher imu_pub=n.advertise<sensor_msgs::Imu>("MEMSimu",6000);
	ros::Publisher imu_rad_pub=n.advertise<sensor_msgs::Imu>("MEMSimuRad",6000);

    ///设置串口属性
	sp.setPort(serial_port);     //设置接口
	sp.setBaudrate(serial_baud);       //设置波特率
    //创建并设置超时时间timeout  https://www.cnblogs.com/visionfeng/p/5614066.html
    serial::Timeout to = serial::Timeout::simpleTimeout(1);
	sp.setTimeout(to);

	///打开串口
	try
	{
		sp.open();
	}
	catch(serial::IOException& e)
	{
		ROS_ERROR_STREAM("Unable to open port.");
		return -1;
	}

    //判断串口是否打开成功
	if(sp.isOpen())
	{
		//https://www.codeleading.com/article/67245272933/
		ROS_INFO_STREAM(serial_port << " is opened.");
	}
	else
	{
		return -1;
	}
	double gyr_x,gyr_y,gyr_z;
	double acc_x,acc_y,acc_z;
	double gyr_x_sum,gyr_y_sum,gyr_z_sum;
	double acc_x_sum,acc_y_sum,acc_z_sum;
    // alarm超时则产生SIGALRM信号。
    // https://blog.csdn.net/qq_22863733/article/details/80349120
	//alarm(1);

    //希望发布信息的速度为50Hz，要和 loop_rate.sleep() 配合使用
    // https://blog.csdn.net/weixin_51060040/article/details/122238461
    ros::Rate loop_rate(100);

	sensor_msgs::Imu imu;
	sensor_msgs::Imu imu_rad;

	while(ros::ok())
	{
	
    //获取缓冲区内的字节数
		size_t num = sp.available();
		if(num!=0)
		{
			// uint8_t buffer[BUF_SIZE]; 
	
			// if(num > BUF_SIZE)
			// 	num = BUF_SIZE;
			// sp.read(buffer,num);
            //读出数据
			uint8_t tmp_buf1[1];
			uint8_t tmp_buf2[1];
			uint8_t buf[LEN-2];
			// uint8_t buf[LEN-1];
			//sp.read(tmp_buf,sizeof(tmp_buf));
			sp.read(tmp_buf1,1);
			if(tmp_buf1[0]==0x0E)
				sp.read(tmp_buf2,1);
				if(tmp_buf2[0]==0xA3)

					sp.read(buf,LEN-2);
					
					unsigned short temp=0x00;
					unsigned short checkOriword=0x00;
					checkOriword = (unsigned short)(0x0E)+(unsigned short)(0xA3<<8);
					for(int i=0;i<LEN/2-1;i++)
					{
						temp=(unsigned short)buf[i*2]+(unsigned short)(buf[i*2+1]<<8);
						checkOriword=checkOriword+temp;
					}
					unsigned short Checksum=0x00;
					Checksum=(unsigned short)buf[LEN-2-2]+(unsigned short)(buf[LEN-1-2]<<8);
					if((checkOriword&0xffff)==Checksum);
						int t=0;
						gyr_x=(double)(ZByte2Double(buf,t));
						gyr_x=gyr_x*gyro_Weight;
					
						t=t+4;
						gyr_y=(double)(ZByte2Double(buf,t));
						gyr_y=gyr_y*gyro_Weight;
					
						t=t+4;
						gyr_z=(double)(ZByte2Double(buf,t));
						gyr_z=gyr_z*gyro_Weight;
					
						t=t+4;
						acc_x=(double)(ZByte2Double(buf,t));
						acc_x=acc_x*acc_Weight;
					
						t=t+4;
						acc_y=(double)(ZByte2Double(buf,t));
						acc_y=acc_y*acc_Weight;
					
						t=t+4;
						acc_z=(double)(ZByte2Double(buf,t));
						acc_z=acc_z*acc_Weight;
					ROS_INFO("%f,%f,%f,%f,%f,%f",gyr_x,gyr_y,gyr_z,acc_x,acc_y,acc_z);
					// sensor_msgs::Imu imu;
					// sensor_msgs::Imu imu_rad;
					imu.header.stamp=ros::Time::now();
					imu.header.frame_id="mems";
					imu.linear_acceleration.x=acc_x*100;
					imu.linear_acceleration.y=acc_y*100;
					imu.linear_acceleration.z=acc_z*100;
					imu.angular_velocity.x=gyr_x*100;
					imu.angular_velocity.y=gyr_y*100;
					imu.angular_velocity.z=gyr_z*100;
					imu_pub.publish(imu);

					imu_rad.header.stamp=ros::Time::now();
					imu_rad.header.frame_id="mems";
					imu_rad.linear_acceleration.x= -acc_z*100;
					imu_rad.linear_acceleration.y=  acc_x*100;
					imu_rad.linear_acceleration.z= -acc_y*100;
					imu_rad.angular_velocity.x= -gyr_z*100;
					imu_rad.angular_velocity.y=  gyr_x*100;
					imu_rad.angular_velocity.z= -gyr_y*100;
					imu_rad_pub.publish(imu_rad);

					loop_rate.sleep();
		}
		
	}
    //关闭串口
	//sp.close();
 
	return 0;
}


