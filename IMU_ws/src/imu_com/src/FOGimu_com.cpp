#include <ros/ros.h>
#include <serial/serial.h>
#include <iostream>
#include <stdio.h>
#include <math.h>
#include <sensor_msgs/Imu.h>
#include <tf/tf.h>
#include <sstream>
#include "geometry_msgs/Point.h"
#include "sensor_msgs/NavSatFix.h"

//https://www.cnblogs.com/Braveliu/p/12219521.html
//用在C与C++混合编写的代码中，意为：如果是在C++下编译的
#ifdef __cplusplus 
extern "C"{     //指示编译器大括号内这部分代码按C语言（而不是C++）的方式进行编译
                //https://www.cnblogs.com/xiangtingshen/p/10980055.html
#endif

// Serial port and baud configurable via ROS params
// (defaults to /dev/ttyUSB0 if not set on param server)
#define LEN			 88
#define BUF_SIZE     (88)


#ifdef __cplusplus
}
#endif

union pp
	{
		float ff;
		unsigned char cc[4];
	}pp1;

double ZByte2DoubleFOG(uint8_t TT[],int i)
{
	double res;
	pp1.cc[0] = TT[0+i];pp1.cc[1] = TT[1+i];pp1.cc[2] = TT[2+i];pp1.cc[3] = TT[3+i];
	res = (double)(pp1.ff);
    return res;
}

double ZByte2DoubleFOGpos(uint8_t TT[],int i)
{

	long dataAll;
	double res;
	dataAll=dataAll&0x0000;
	dataAll=(long)((TT[3+i])<<24)+(long)(TT[2+i]<<16)+(long)(TT[1+i]<<8)+(long)(TT[0+i]);
	res=(double)(dataAll);
    return res;
}

int FindChar(uint8_t TT[],int RWordN, int num)
{
	int k=num;
	unsigned char ch;
	short checkWord;
	short checkOriWord;
	int i=0;
   	while(i<k-RWordN+1)
	// while(i<k)
	{
		bool ok=true,ok1=true,ok2=true;
		ch=TT[i+0];
		ok=ok&&((ch&0xff)==0x99);
		ch=TT[i+1];
		ok=ok&&((ch&0xff)==0x66);		

		checkOriWord=(short)TT[i+2];
		for(int j=3;j<RWordN-1;j++)
		{ 
			checkOriWord=checkOriWord+((short)TT[i+j]);
		}	
		ok2=ok2&&((unsigned char )(checkOriWord&0x000000ff)==(TT[i+RWordN-1]));

		if(ok&&ok1&&ok2) {return(i);}
		i++;
	}
	return(0); 
}


double Lat0=45.7278, Lon0=126.6528, Alt0=150.0;

int main(int argc, char** argv)
{
	int rev = 0;
    //初始化节点
	ros::init(argc, argv, "serial_Fog");
    //声明节点句柄
	ros::NodeHandle n;
	ros::NodeHandle private_nh("~");
	// double gyro_Weight=pow(2,-33);
	// double acc_Weight=0.3048*pow(2,-27);
    //声明串口对象
	serial::Serial sp;

	// --- Configurable parameters (was hardcoded) ---
	std::string serial_port;
	int serial_baud;
	private_nh.param<std::string>("port", serial_port, "/dev/ttyUSB0");
	private_nh.param<int>("baud", serial_baud, 115200);
	private_nh.param<double>("lat0", Lat0, 45.7278);
	private_nh.param<double>("lon0", Lon0, 126.6528);
	private_nh.param<double>("alt0", Alt0, 150.0);

	ros::Publisher imu_pub=n.advertise<sensor_msgs::Imu>("FOGimu",6000);
	ros::Publisher imu_rad_pub=n.advertise<sensor_msgs::Imu>("FOGimuRad",6000);
	ros::Publisher gnss_pub=n.advertise<sensor_msgs::NavSatFix>("gnss",6000);
	ros::Publisher FOGpose_pub=n.advertise<geometry_msgs::Point>("FOGpose",6000);
	ros::Publisher GPSpose_pub=n.advertise<geometry_msgs::Point>("GPSpose",6000);

    ///设置串口属性
	sp.setPort(serial_port);     //设置接口
	sp.setBaudrate(serial_baud);       //设置波特率
    //创建并设置超时时间timeout  https://www.cnblogs.com/visionfeng/p/5614066.html
    serial::Timeout to = serial::Timeout::simpleTimeout(1000);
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
	
	int zhuangding_flag = 1;
	/***********************FOG启动*************************/
	// 发送串口数据
	//char SendByte[64];
	if(zhuangding_flag==1){
		uint8_t SendByte[64];
		char SendValue[48];
		char WQX[] = "$FXCMD,MANPOS,";
		int k = -1, ValueLen = 0;
		for (int i = 0; i < 14; i++)
			SendByte[++k] = WQX[i];
		ValueLen = sprintf(SendValue, "%f,%f,%f", Lat0, Lon0, Alt0);
		for (int i = 0; i < ValueLen; i++)
			SendByte[++k] = SendValue[i];
		SendByte[++k] = '*';

		char CheckBit = 0;
		char temp = 0;
		for (int i = 1; i < k; i++)
			CheckBit ^= SendByte[i];
		temp = (CheckBit >> 4) & 0x0f;
		if (temp < 10)
			SendByte[++k] = temp + 48;
		else
			SendByte[++k] = temp + 55;
		temp = CheckBit & 0x0f;
		if (temp < 10)
			SendByte[++k] = temp + 48;
		else
			SendByte[++k] = temp + 55;

		SendByte[++k] = '\r';
		SendByte[++k] = '\n';
		//printf(SendByte);
		//ROS_INFO("%u\n", SendByte);
		//ROS_INFO_STREAM(“0x%08X”,SendByte);
		k = k+1;
		for(int i=0; i<k; i++)
			{
				//16进制的方式打印到屏幕
				std::cout << std::hex << (SendByte[i] & 0xff) << " ";
			}
		sp.write(SendByte, k);  
		ros::Duration(1.0).sleep(); //暂停1秒等待FOG响应
	}
	
	/***********************FOG接收*************************/
	double gyr_x,gyr_y,gyr_z;
	double acc_x,acc_y,acc_z;
	double gyr_x_sum,gyr_y_sum,gyr_z_sum;
	double acc_x_sum,acc_y_sum,acc_z_sum;
	double roll,yaw,pitch;
	geometry_msgs::Quaternion q;
	geometry_msgs::Point FOGpose;
	geometry_msgs::Point GPSpose;
	// geometry_msgs::PointStamped GPSpose;
	sensor_msgs::Imu imu;
	sensor_msgs::Imu imu_rad;
	sensor_msgs::NavSatFix gnss;
    // alarm超时则产生SIGALRM信号。
    // https://blog.csdn.net/qq_22863733/article/details/80349120
	//alarm(1);

    //希望发布信息的速度为100Hz，要和 loop_rate.sleep() 配合使用
    // https://blog.csdn.net/weixin_51060040/article/details/122238461
    ros::Rate loop_rate(100);
	int start_ind=0;
	// while(start_ind==0){
	// 	size_t num = sp.available();
	// ROS_INFO("%d", num);
	// uint8_t buffer[num]; 
	// sp.read(buffer,num);
	// start_ind = FindChar(buffer, BUF_SIZE, num);
	// std::cout<<start_ind<<std::endl;
	// size_t num2 = 88-(num-1-start_ind)%88;
	// uint8_t buffer2[num2]; 
	// sp.read(buffer2,num2);
	// }

	int count=0;
	uint8_t jiaoyan1[1]; 
	uint8_t jiaoyan2[1]; 
	uint8_t buf[BUF_SIZE-2]; 
	while(ros::ok())
	//while(ros::ok())
	{

		size_t num = sp.available();
		
		if(num!=0)
		{
			// ROS_INFO("%d", num);
			//获取缓冲区内的字节数
			// if(num > BUF_SIZE)
			// 	num = BUF_SIZE;                        
			// uint8_t buf[num]; 
			// sp.read(buf,num);
			// ROS_INFO("%d", num);
            //读出数据
			//uint8_t tmp_buf[2];
			// uint8_t buf[LEN];
			//sp.read(tmp_buf,sizeof(tmp_buf));
			// start_ind = FindChar(buf, BUF_SIZE, num);
			// ROS_INFO("%d", start_ind);
			// int start_ind=0;
			sp.read(jiaoyan1,1);
			if(jiaoyan1[0]==0x99)
			{
				sp.read(jiaoyan2,1);
				if(jiaoyan2[0]==0x66)
				{
					sp.read(buf,BUF_SIZE-2);
					unsigned short temp=0x00;
					unsigned short checkOriword=0x00;
					unsigned short state;
					start_ind = -2;
					// for(int i=0;i<LEN/2-1;i++)
					// {
					// 	temp=(unsigned short)buf[i*2]+(unsigned short)(buf[i*2+1]<<8);
					// 	checkOriword=checkOriword+temp;
					// }
					// unsigned short Checksum=0x00;
					// Checksum=(unsigned short)buf[LEN-2]+(unsigned short)(buf[LEN-1]<<8);
					// if((checkOriword&0xffff)==Checksum);
					int t=37;
					t = t+start_ind;
					gyr_x=(double)(ZByte2DoubleFOG(buf,t));
				
					t=t+4;
					gyr_y=(double)(ZByte2DoubleFOG(buf,t));
				
					t=t+4;
					gyr_z=(double)(ZByte2DoubleFOG(buf,t));
				
					t=t+4;
					acc_x=(double)(ZByte2DoubleFOG(buf,t));
				
					t=t+4;
					acc_y=(double)(ZByte2DoubleFOG(buf,t));
				
					t=t+4;
					acc_z=(double)(ZByte2DoubleFOG(buf,t));

					roll = (double)(ZByte2DoubleFOG(buf,25+start_ind));
					yaw = (double)(ZByte2DoubleFOG(buf,29+start_ind));
					pitch = (double)(ZByte2DoubleFOG(buf,33+start_ind));

					FOGpose.x = ZByte2DoubleFOGpos(buf,7+start_ind)*180.0/2147483647.0; // FOG纬度
					FOGpose.y = ZByte2DoubleFOGpos(buf,15+start_ind)*180.0/2147483647.0; // FOG径度
					FOGpose.z = ZByte2DoubleFOGpos(buf,11+start_ind)*3000.0/4294967295.0;// FOG高度
					// FOGpose.orientation=tf::createQuaternionMsgFromRollPitchYaw(roll,pitch,yaw);
					

					// //解析数据
					// double tmp[3];
					// for (int i = 0; i < 3; i++)
					// {
					// 	tmp[i] = buf[4*i+61]+256*buf[4*i+62]+256*256*buf[4*i+63]+256*256*256*buf[4*i+64];
					// }

					// GPSpose.point.x = tmp[0] *180.0 / 2147483647.0;
					// GPSpose.point.y = tmp[1] *180.0 / 2147483647.0;
					// GPSpose.point.z = tmp[2] / 100.0;

					GPSpose.x = ZByte2DoubleFOGpos(buf,61+start_ind)*180.0/2147483647.0; // gps纬度
					GPSpose.y = ZByte2DoubleFOGpos(buf,65+start_ind)*180.0/2147483647.0; // gps径度
					GPSpose.z = ZByte2DoubleFOGpos(buf,69+start_ind)*3000.0/4294967295.0;// gps高度

					gnss.latitude = ZByte2DoubleFOGpos(buf,61+start_ind)*180.0/2147483647.0; // gps纬度
					gnss.longitude= ZByte2DoubleFOGpos(buf,65+start_ind)*180.0/2147483647.0; // gps径度
					gnss.altitude = ZByte2DoubleFOGpos(buf,69+start_ind)*3000.0/4294967295.0;// gps高度
					gnss.status.status = buf[83+start_ind];

					// GPSpose.x = 1.0; // gps纬度
					// GPSpose.y = 2.0; // gps径度
					// GPSpose.z = 3.0; // gps高度

					// GPSpose.point.x = ZByte2DoubleFOGpos(buf,61+start_ind)*180.0/2147483647.0; // gps纬度
					// GPSpose.point.y = ZByte2DoubleFOGpos(buf,65+start_ind)*180.0/2147483647.0; // gps径度
					// GPSpose.point.z = ZByte2DoubleFOGpos(buf,69+start_ind)*3000.0/4294967295.0;// gps高度
					// GPSpose.orientation=tf::createQuaternionMsgFromRollPitchYaw(roll,pitch,yaw);
					// GPSpose.header.stamp=ros::Time::now();
					// GPSpose.header.frame_id="gps";

					state = buf[85+start_ind];

					if(state==0xFF)
					{
						ROS_INFO("init_align: %f,%f,%f,%f,%f,%f attitude:%f,%f,%f,%d,GPS_status:%d",gyr_x,gyr_y,gyr_z,acc_x,acc_y,acc_z, 
						 roll, yaw, pitch,count,gnss.status.status);
					}
					else{
						ROS_INFO("navigation: %f,%f,%f,%f,%f,%f,attitude:%f,%f,%f,%d,GPS_status:%d",gyr_x,gyr_y,gyr_z,acc_x,acc_y,acc_z, 
						 roll, yaw, pitch,count,gnss.status.status);					
						 }

					gnss.header.stamp=ros::Time::now();
					gnss.header.frame_id="gnss";	
					

					imu.header.stamp=ros::Time::now();
					imu.header.frame_id="fog";
					imu.linear_acceleration.x=acc_x;
					imu.linear_acceleration.y=acc_y;
					imu.linear_acceleration.z=acc_z;
					imu.angular_velocity.x=gyr_x;
					imu.angular_velocity.y=gyr_y;
					imu.angular_velocity.z=gyr_z;
					imu.orientation=tf::createQuaternionMsgFromRollPitchYaw(roll*M_PI/180,pitch*M_PI/180,yaw*M_PI/180);
					imu_pub.publish(imu);

					imu_rad.header.stamp=ros::Time::now();
					imu_rad.header.frame_id="fog";
					imu_rad.linear_acceleration.x=acc_x;
					imu_rad.linear_acceleration.y=acc_y;
					imu_rad.linear_acceleration.z=acc_z;
					imu_rad.angular_velocity.x=gyr_x/180.0*M_PI;
					imu_rad.angular_velocity.y=gyr_y/180.0*M_PI;
					imu_rad.angular_velocity.z=gyr_z/180.0*M_PI;
					imu_rad.orientation=tf::createQuaternionMsgFromRollPitchYaw(roll*M_PI/180,pitch*M_PI/180,yaw*M_PI/180);
					imu_rad_pub.publish(imu_rad);

					FOGpose_pub.publish(FOGpose);
					GPSpose_pub.publish(GPSpose);	
					gnss_pub.publish(gnss);				
					count++;
					loop_rate.sleep();
				}
			}	
		
		
		}
		
	}
    //关闭串口
	sp.close();
	return 0;
}


