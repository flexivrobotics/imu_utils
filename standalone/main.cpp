// Non-ROS Allan variance analysis for IMU data, reusing the allan_gyr /
// allan_acc / fitallan_gyr / fitallan_acc math from imu_an.cpp.
//
// Input is a CSV file with one sample per line:
//   timestamp_ns,wx,wy,wz,ax,ay,az
// where wx/wy/wz are gyro rates in rad/s and ax/ay/az are accelerations in
// m/s^2 (EuRoC / Kalibr imu0.csv layout). Lines that don't parse as 7 numbers
// (e.g. a CSV header) are skipped.

#include "../src/acc_lib/allan_acc.h"
#include "../src/acc_lib/fitallan_acc.h"
#include "../src/gyr_lib/allan_gyr.h"
#include "../src/gyr_lib/fitallan_gyr.h"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <string>
#include <vector>

namespace
{

struct ImuSample
{
    double t;  // seconds
    double wx, wy, wz;  // rad/s
    double ax, ay, az;  // m/s^2
};

std::vector< ImuSample >
readCsv( const std::string& path )
{
    std::ifstream fin( path );
    if ( !fin.is_open( ) )
    {
        std::cerr << "Failed to open input file: " << path << std::endl;
        std::exit( 1 );
    }

    std::vector< ImuSample > samples;
    std::string line;
    while ( std::getline( fin, line ) )
    {
        if ( !line.empty( ) && line.back( ) == '\r' )
            line.pop_back( );
        if ( line.empty( ) )
            continue;

        std::replace( line.begin( ), line.end( ), ',', ' ' );
        std::istringstream iss( line );

        double ts_ns;
        ImuSample s;
        if ( !( iss >> ts_ns >> s.wx >> s.wy >> s.wz >> s.ax >> s.ay >> s.az ) )
            continue;  // skips header rows / malformed lines

        s.t = ts_ns * 1e-9;
        samples.push_back( s );
    }
    return samples;
}

void
writeData3( const std::string& data_save_path,
            const std::string& sensor_name,
            const std::vector< double >& ts,
            const std::vector< double >& d_x,
            const std::vector< double >& d_y,
            const std::vector< double >& d_z )
{
    std::ofstream out_t, out_x, out_y, out_z;
    out_t.open( data_save_path + "data_" + sensor_name + "_t.txt", std::ios::trunc );
    out_x.open( data_save_path + "data_" + sensor_name + "_x.txt", std::ios::trunc );
    out_y.open( data_save_path + "data_" + sensor_name + "_y.txt", std::ios::trunc );
    out_z.open( data_save_path + "data_" + sensor_name + "_z.txt", std::ios::trunc );
    out_t << std::setprecision( 10 );
    out_x << std::setprecision( 10 );
    out_y << std::setprecision( 10 );
    out_z << std::setprecision( 10 );

    for ( std::size_t index = 0; index < ts.size( ); ++index )
    {
        out_t << ts[index] << '\n';
        out_x << d_x[index] << '\n';
        out_y << d_y[index] << '\n';
        out_z << d_z[index] << '\n';
    }
}

void
writeYAML( const std::string& data_path,
           const std::string& sensor_name,
           const imu::FitAllanGyr& gyr_x,
           const imu::FitAllanGyr& gyr_y,
           const imu::FitAllanGyr& gyr_z,
           const imu::FitAllanAcc& acc_x,
           const imu::FitAllanAcc& acc_y,
           const imu::FitAllanAcc& acc_z )
{
    cv::FileStorage fs( data_path + sensor_name + "_imu_param.yaml", cv::FileStorage::WRITE );

    fs << "type" << "IMU";
    fs << "name" << sensor_name;

    fs << "Gyr";
    fs << "{";
    fs << "unit" << " rad/s";
    fs << "unit_rrw" << " rad/s/sqrt(s)";
    fs << "avg-axis";
    fs << "{";
    fs << "gyr_n" << ( gyr_x.getWhiteNoise( ) + gyr_y.getWhiteNoise( ) + gyr_z.getWhiteNoise( ) ) / 3;
    fs << "gyr_w" << ( gyr_x.getBiasInstability( ) + gyr_y.getBiasInstability( ) + gyr_z.getBiasInstability( ) ) / 3;
    fs << "gyr_rrw" << ( gyr_x.getRateRandomWalk( ) + gyr_y.getRateRandomWalk( ) + gyr_z.getRateRandomWalk( ) ) / 3;
    fs << "}";
    fs << "x-axis";
    fs << "{";
    fs << "gyr_n" << gyr_x.getWhiteNoise( );
    fs << "gyr_w" << gyr_x.getBiasInstability( );
    fs << "gyr_rrw" << gyr_x.getRateRandomWalk( );
    fs << "}";
    fs << "y-axis";
    fs << "{";
    fs << "gyr_n" << gyr_y.getWhiteNoise( );
    fs << "gyr_w" << gyr_y.getBiasInstability( );
    fs << "gyr_rrw" << gyr_y.getRateRandomWalk( );
    fs << "}";
    fs << "z-axis";
    fs << "{";
    fs << "gyr_n" << gyr_z.getWhiteNoise( );
    fs << "gyr_w" << gyr_z.getBiasInstability( );
    fs << "gyr_rrw" << gyr_z.getRateRandomWalk( );
    fs << "}";
    fs << "}";

    fs << "Acc";
    fs << "{";
    fs << "unit" << " m/s^2";
    fs << "unit_rrw" << " m/s^2/sqrt(s)";
    fs << "avg-axis";
    fs << "{";
    fs << "acc_n" << ( acc_x.getWhiteNoise( ) + acc_y.getWhiteNoise( ) + acc_z.getWhiteNoise( ) ) / 3;
    fs << "acc_w" << ( acc_x.getBiasInstability( ) + acc_y.getBiasInstability( ) + acc_z.getBiasInstability( ) ) / 3;
    fs << "acc_rrw" << ( acc_x.getRateRandomWalk( ) + acc_y.getRateRandomWalk( ) + acc_z.getRateRandomWalk( ) ) / 3;
    fs << "}";
    fs << "x-axis";
    fs << "{";
    fs << "acc_n" << acc_x.getWhiteNoise( );
    fs << "acc_w" << acc_x.getBiasInstability( );
    fs << "acc_rrw" << acc_x.getRateRandomWalk( );
    fs << "}";
    fs << "y-axis";
    fs << "{";
    fs << "acc_n" << acc_y.getWhiteNoise( );
    fs << "acc_w" << acc_y.getBiasInstability( );
    fs << "acc_rrw" << acc_y.getRateRandomWalk( );
    fs << "}";
    fs << "z-axis";
    fs << "{";
    fs << "acc_n" << acc_z.getWhiteNoise( );
    fs << "acc_w" << acc_z.getBiasInstability( );
    fs << "acc_rrw" << acc_z.getRateRandomWalk( );
    fs << "}";
    fs << "}";

    fs.release( );
}

}  // namespace

int
main( int argc, char** argv )
{
    if ( argc < 4 )
    {
        std::cerr << "Usage: " << argv[0]
                   << " <input_csv> <imu_name> <output_dir> [max_time_min=120] [max_cluster=100]\n"
                   << "  input_csv:  lines of 'timestamp_ns,wx,wy,wz,ax,ay,az'"
                      " (gyro rad/s, accel m/s^2)\n";
        return 1;
    }

    const std::string input_csv = argv[1];
    const std::string imu_name  = argv[2];
    std::string data_save_path  = argv[3];
    if ( !data_save_path.empty( ) && data_save_path.back( ) != '/' )
        data_save_path += '/';

    const int max_time_min = argc > 4 ? std::stoi( argv[4] ) : 120;
    const int max_cluster  = argc > 5 ? std::stoi( argv[5] ) : 100;

    std::cout << "Reading IMU data from " << input_csv << " ..." << std::endl;
    std::vector< ImuSample > samples = readCsv( input_csv );
    std::cout << "Loaded " << samples.size( ) << " samples." << std::endl;
    if ( samples.empty( ) )
    {
        std::cerr << "No valid samples parsed from " << input_csv << std::endl;
        return 1;
    }

    imu::AllanGyr gyr_x( "gyr x", max_cluster );
    imu::AllanGyr gyr_y( "gyr y", max_cluster );
    imu::AllanGyr gyr_z( "gyr z", max_cluster );
    imu::AllanAcc acc_x( "acc x", max_cluster );
    imu::AllanAcc acc_y( "acc y", max_cluster );
    imu::AllanAcc acc_z( "acc z", max_cluster );

    const double start_t = samples.front( ).t;
    for ( const auto& s : samples )
    {
        if ( ( s.t - start_t ) / 60.0 > max_time_min )
            break;

        gyr_x.pushRadPerSec( s.wx, s.t );
        gyr_y.pushRadPerSec( s.wy, s.t );
        gyr_z.pushRadPerSec( s.wz, s.t );
        acc_x.pushMPerSec2( s.ax, s.t );
        acc_y.pushMPerSec2( s.ay, s.t );
        acc_z.pushMPerSec2( s.az, s.t );
    }

    gyr_x.calc( );
    std::vector< double > gyro_v_x  = gyr_x.getVariance( );
    std::vector< double > gyro_d_x  = gyr_x.getDeviation( );
    std::vector< double > gyro_ts_x = gyr_x.getTimes( );

    gyr_y.calc( );
    std::vector< double > gyro_v_y  = gyr_y.getVariance( );
    std::vector< double > gyro_d_y  = gyr_y.getDeviation( );
    std::vector< double > gyro_ts_y = gyr_y.getTimes( );

    gyr_z.calc( );
    std::vector< double > gyro_v_z  = gyr_z.getVariance( );
    std::vector< double > gyro_d_z  = gyr_z.getDeviation( );
    std::vector< double > gyro_ts_z = gyr_z.getTimes( );

    std::cout << "Gyro X " << std::endl;
    imu::FitAllanGyr fit_gyr_x( gyro_v_x, gyro_ts_x, gyr_x.getFreq( ) );
    std::cout << "  bias " << gyr_x.getAvgValue( ) / 3600 << " degree/s" << std::endl;
    std::cout << "-------------------" << std::endl;

    std::cout << "Gyro y " << std::endl;
    imu::FitAllanGyr fit_gyr_y( gyro_v_y, gyro_ts_y, gyr_y.getFreq( ) );
    std::cout << "  bias " << gyr_y.getAvgValue( ) / 3600 << " degree/s" << std::endl;
    std::cout << "-------------------" << std::endl;

    std::cout << "Gyro z " << std::endl;
    imu::FitAllanGyr fit_gyr_z( gyro_v_z, gyro_ts_z, gyr_z.getFreq( ) );
    std::cout << "  bias " << gyr_z.getAvgValue( ) / 3600 << " degree/s" << std::endl;
    std::cout << "-------------------" << std::endl;

    std::vector< double > gyro_sim_d_x = fit_gyr_x.calcSimDeviation( gyro_ts_x );
    std::vector< double > gyro_sim_d_y = fit_gyr_y.calcSimDeviation( gyro_ts_y );
    std::vector< double > gyro_sim_d_z = fit_gyr_z.calcSimDeviation( gyro_ts_z );

    writeData3( data_save_path, imu_name + "_sim_gyr", gyro_ts_x, gyro_sim_d_x, gyro_sim_d_y, gyro_sim_d_z );
    writeData3( data_save_path, imu_name + "_gyr", gyro_ts_x, gyro_d_x, gyro_d_y, gyro_d_z );

    std::cout << "==============================================" << std::endl;
    std::cout << "==============================================" << std::endl;

    acc_x.calc( );
    std::vector< double > acc_v_x  = acc_x.getVariance( );
    std::vector< double > acc_d_x  = acc_x.getDeviation( );
    std::vector< double > acc_ts_x = acc_x.getTimes( );

    acc_y.calc( );
    std::vector< double > acc_v_y  = acc_y.getVariance( );
    std::vector< double > acc_d_y  = acc_y.getDeviation( );
    std::vector< double > acc_ts_y = acc_y.getTimes( );

    acc_z.calc( );
    std::vector< double > acc_v_z  = acc_z.getVariance( );
    std::vector< double > acc_d_z  = acc_z.getDeviation( );
    std::vector< double > acc_ts_z = acc_z.getTimes( );

    std::cout << "acc X " << std::endl;
    imu::FitAllanAcc fit_acc_x( acc_v_x, acc_ts_x, acc_x.getFreq( ) );
    std::cout << "-------------------" << std::endl;

    std::cout << "acc y " << std::endl;
    imu::FitAllanAcc fit_acc_y( acc_v_y, acc_ts_y, acc_y.getFreq( ) );
    std::cout << "-------------------" << std::endl;

    std::cout << "acc z " << std::endl;
    imu::FitAllanAcc fit_acc_z( acc_v_z, acc_ts_z, acc_z.getFreq( ) );
    std::cout << "-------------------" << std::endl;

    std::vector< double > acc_sim_d_x = fit_acc_x.calcSimDeviation( acc_ts_x );
    std::vector< double > acc_sim_d_y = fit_acc_y.calcSimDeviation( acc_ts_x );
    std::vector< double > acc_sim_d_z = fit_acc_z.calcSimDeviation( acc_ts_x );

    writeData3( data_save_path, imu_name + "_sim_acc", acc_ts_x, acc_sim_d_x, acc_sim_d_y, acc_sim_d_z );
    writeData3( data_save_path, imu_name + "_acc", acc_ts_x, acc_d_x, acc_d_y, acc_d_z );

    writeYAML( data_save_path, imu_name, fit_gyr_x, fit_gyr_y, fit_gyr_z, fit_acc_x, fit_acc_y, fit_acc_z );

    std::cout << "Wrote results to " << data_save_path << imu_name << "_imu_param.yaml" << std::endl;

    return 0;
}
