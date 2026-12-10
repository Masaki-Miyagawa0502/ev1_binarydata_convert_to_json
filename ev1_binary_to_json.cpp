// Convert the ev1 EV Series stream listed in session.json to analyze.py-compatible JSON.
// Build: g++ -std=c++17 -O2 -Wall -Wextra ev1_bin_to_json.cpp -o ev1_bin_to_json
// Run:   ./ev1_bin_to_json /path/to/session.json [/path/to/output.json]
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

static uint16_t u16(const std::vector<uint8_t>& b, size_t p){
    return uint16_t(b[p])|uint16_t(b[p+1])<<8;
}
static int16_t i16(const std::vector<uint8_t>& b, size_t p){
    uint16_t x=u16(b, p);
    int16_t v;
    std::memcpy(&v, &x, 2);
    return v;
}
static uint32_t u32(const std::vector<uint8_t>& b, size_t p){
    return uint32_t(b[p])|uint32_t(b[p+1])<<8|uint32_t(b[p+2])<<16|uint32_t(b[p+3])<<24;
}
static int32_t i32(const std::vector<uint8_t>& b, size_t p){
    uint32_t x=u32(b, p);
    int32_t v;
    std::memcpy(&v, &x, 4);
    return v;
}
static float f32(const std::vector<uint8_t>& b, size_t p){
    uint32_t x=u32(b, p);
    float v;
    std::memcpy(&v, &x, 4);
    return v;
}
static uint16_t crc16(const std::vector<uint8_t>& b, size_t begin, size_t end){
    uint16_t c=0xffff;

    for(size_t i=begin; i<end; ++i)
    {
        c^=uint16_t(b[i])<<8;

        for(int k=0; k<8; ++k)
            c=(c&0x8000)?uint16_t((c<<1)^0x1021):uint16_t(c<<1);
    }
    return c;
}
static std::string quote(const std::string& s){
    std::ostringstream o;
    o<<'"';

    for(unsigned char c:s)
    {
        switch(c){
        case '"': o<<"\\\"";
            break;
        case '\\': o<<"\\\\";
            break;
        case '\n': o<<"\\n";
            break;
        case '\r': o<<"\\r";
            break;
        case '\t': o<<"\\t";
            break;
        default:

            if(c<0x20)
                o<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<int(c)<<std::dec;
            else
                o<<char(c);
        }
    }
    o<<'"';
    return o.str();
}
static std::string num(double x){
    if(!std::isfinite(x))
        return "null";
    std::ostringstream o;
    o<<std::setprecision(9)<<x;
    return o.str();
}
// Convert a Gregorian UTC date to days since the Unix epoch (Howard Hinnant algorithm).
static int64_t days_from_civil(int year, unsigned month, unsigned day){
    year -= month <= 2;
    const int era = (year >= 0 ? year : year - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(year - era * 400);
    const unsigned doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return int64_t(era) * 146097 + int64_t(doe) - 719468;
}
static bool gnss_utc_us(const std::vector<uint8_t>& b, size_t p, int64_t& utc_us){
    const int year = u16(b, p + 62);
    const unsigned month = b[p + 64], day = b[p + 65];
    const unsigned hour = b[p + 66], minute = b[p + 67], second = b[p + 68];
    const unsigned subsecond = b[p + 69];
    if(year < 1970 || month < 1 || month > 12 || day < 1 || day > 31 ||
       hour > 23 || minute > 59 || second > 60 || subsecond > 4)
        return false;
    utc_us = (days_from_civil(year, month, day) * 86400 + hour * 3600 + minute * 60 + second) * 1000000LL + subsecond * 200000LL;
    return true;
}
using Fields=std::vector<std::pair<std::string, std::string> >;
static void add(Fields& f, const std::string& k, double v){
    f.emplace_back(k, num(v));
}
static std::string fields_json(const Fields& f){
    std::string s="{";

    for(size_t i=0; i<f.size(); ++i)
    {
        if(i)
            s+=", ";
        s+=quote(f[i].first)+": "+f[i].second;
    }
    return s+"}";
}
static bool decode(const std::vector<uint8_t>& b, size_t p, uint8_t cmd, std::string& kind, Fields& f){
    switch(cmd){
    case 0x10: kind="euler";
        add(f, "device_timestamp_us", double(u32(b, p+4))*1000);
        add(f, "yaw_deg", f32(b, p+8));
        add(f, "pitch_deg", f32(b, p+12));
        add(f, "roll_deg", f32(b, p+16));
        return true;
    case 0x11: kind="quaternion";
        add(f, "device_timestamp_us", double(u32(b, p+4))*1000);

        for(int i=0; i<4; ++i)
            add(f, std::string(1, "wxyz"[i]), f32(b, p+8+i*4));
        return true;
    case 0x12: kind="imu";
        add(f, "device_timestamp_us", double(u32(b, p+4))*1000);

        for(int i=0; i<3; ++i)
            add(f, std::string("g")+"xyz"[i], f32(b, p+8+i*4));

        for(int i=0; i<3; ++i)
            add(f, std::string("a")+"xyz"[i], f32(b, p+20+i*4));
        add(f, "temperature_raw", i16(b, p+32));
        return true;
    case 0x13: {
        kind="gnss";
        add(f, "velocity", f32(b, p+4));
        add(f, "up_velocity", f32(b, p+8));
        add(f, "latitude_raw", i32(b, p+12));
        add(f, "longitude_raw", i32(b, p+16));
        add(f, "altitude", f32(b, p+20));
        add(f, "course", f32(b, p+24));
        f.emplace_back("data_exist", std::to_string(b[p+28]));
        f.emplace_back("fix_mode", std::to_string(b[p+29]));
        add(f, "sv_type", u16(b, p+30));

        for(int i=0; i<4; ++i)
        {
            double v=f32(b, p+32+4*i);
            add(f, i==0?"hvar_m2":i==1?"vvar_m2":i==2?"hvar_speed_m2ps2":"vvar_speed_m2ps2", v*(i<2?0.1:0.1/(3.6*3.6)));
        }

        for(int i=0; i<3; ++i)
        {
            const char* raw[]={"pdop_raw", "hdop_raw", "vdop_raw"};
            const char* out[]={"pdop", "hdop", "vdop"};
            f.emplace_back(raw[i], std::to_string(b[p+48+i]));
            add(f, out[i], b[p+48+i]*.1);
        }
        f.emplace_back("svnum", std::to_string(b[p+51]));
        add(f, "major_axis", f32(b, p+52));
        add(f, "minor_axis", f32(b, p+56));
        add(f, "orient_raw", i16(b, p+60));

        for(int i=0; i<6; ++i)
        {
            const char* keys[]={"year", "month", "day", "hour", "minute", "second"};
            add(f, keys[i], i==0?u16(b, p+62):b[p+64+i-1]);
        }
        f.emplace_back("subsec_raw", std::to_string(b[p+69]));
        add(f, "device_timestamp_us", double(u32(b, p+70))*1000);
        return true;
    }
    case 0x14: kind="fusion";
        add(f, "device_timestamp_us", double(u32(b, p+4))*1000);
        add(f, "latitude_raw", i32(b, p+8));
        add(f, "longitude_raw", i32(b, p+12));
        add(f, "altitude", f32(b, p+16));
        add(f, "course", f32(b, p+20));
        add(f, "velocity", f32(b, p+24));
        f.emplace_back("confidence", num(b[p+28]/255.0));
        f.emplace_back("reliability", num(b[p+29]/255.0));
        return true;
    }
    return false;
}
int main(int argc, char**argv){
    if(argc<2||argc>3)
    {
        std::cerr<<"Usage: "<<argv[0]<<" session.json [output.json]\n";
        return 2;
    }
    std::string session=argv[1];
    std::ifstream sf(session);

    if(!sf)
    {
        std::cerr<<"Cannot open session: "<<session<<"\n";
        return 1;
    }
    std::string meta((std::istreambuf_iterator<char>(sf)), {});
    std::regex obj(R"(\{[^{}]*\"name\"\s*:\s*\"ev1\"[^{}]*\})");
    std::smatch m;

    if(!std::regex_search(meta, m, obj))
    {
        std::cerr<<"No ev1 entry in session.json\n";
        return 1;
    }
    std::smatch fm;
    std::string entry=m.str();

    if(!std::regex_search(entry, fm, std::regex(R"(\"file\"\s*:\s*\"([^\"]+)\")")))
    {
        std::cerr<<"ev1 entry has no file\n";
        return 1;
    }
    std::string input=std::string(session.substr(0, session.find_last_of("/\\")+1))+fm[1].str();
    std::string output=argc==3?argv[2]:input+".json";
    std::ifstream in(input, std::ios::binary);

    if(!in)
    {
        std::cerr<<"Cannot open ev1 bin: "<<input<<"\n";
        return 1;
    }
    std::vector<uint8_t>b((std::istreambuf_iterator<char>(in)), {});
    std::ofstream out(output);

    if(!out)
    {
        std::cerr<<"Cannot create output: "<<output<<"\n";
        return 1;
    }
    const std::map<uint8_t, int> expected={{0x10, 19}, {0x11, 23}, {0x12, 33}, {0x13, 73}, {0x14, 29}};
    std::map<std::string, uint64_t> counts;
    uint64_t crc=0, lenerr=0, unknown=0, discard=0;
    size_t p=0;
    bool first=true;
    bool has_utc_sync=false;
    int64_t utc_offset_us=0, sync_device_us=0, sync_unix_us=0;
    uint64_t utc_sync_count=0;
    out<<"{\n  \"schema_version\": 4,\n  \"device_name\": \"ev1\",\n  \"device_type\": \"ev_series\",\n  \"source_file\": "<<quote(input)<<",\n  \"source_bytes\": "<<b.size()<<",\n  \"host_rx_timestamp_available\": false,\n  \"notes\": [\"Raw serial files contain no host RX timestamps; original device clocks are retained.\",\"NaN and Infinity are represented by null.\",\"EV unknown commands are retained as payload_hex, without interpreting them.\"],\n  \"units\": {\"ev_series\": \"sensor timestamps: us; angles/course/gyro: deg, deg/s; acceleration: m/s^2; latitude_raw/longitude_raw: 1e-7 deg/source unit; altitude: m; gnss velocity: km/h; fusion velocity: m/s; temperature_raw: 0.01 degC/source unit\"},\n  \"records\": [\n";
    out<<"{\n  \"schema_version\": 4,\n  \"device_name\": \"ev1\",\n  \"device_type\": \"ev_series\",\n  \"source_file\": "<<quote(input)<<",\n  \"source_bytes\": "<<b.size()<<",\n  \"host_rx_timestamp_available\": false,\n  \"notes\": [\"Raw serial files contain no host RX timestamps; original device clocks are retained.\",\"NaN and Infinity are represented by null.\",\"EV unknown commands are retained as payload_hex, without interpreting them.\"],\n  \"units\": {\"ev_series\": \"device_timestamp_us is Unix epoch microseconds after the first valid GNSS time sync; earlier records use device uptime microseconds. Angles/course/gyro: deg, deg/s; acceleration: m/s^2; latitude_raw/longitude_raw: 1e-7 deg/source unit; altitude: m; gnss velocity: km/h; fusion velocity: m/s; temperature_raw: 0.01 degC/source unit\"},\n  \"records\": [\n";

    while(p+1<b.size())
    {
        if(b[p]!=0xaa||b[p+1]!=0x55)
        {
            ++p;
            ++discard;
            continue;
        }

        if(p+3>b.size())
            break;
        uint8_t length=b[p+2];

        if(length<3)
        {
            ++lenerr;
            ++p;
            continue;
        }
        size_t n=3+length;

        if(p+n>b.size())
            break;
        uint16_t got=u16(b, p+n-2);

        if(crc16(b, p, p+n-2)!=got)
        {
            ++crc;
            ++p;
            continue;
        }
        uint8_t cmd=b[p+3];
        std::string kind;
        Fields f;
        auto it=expected.find(cmd);

        if(it==expected.end())
        {
            ++unknown;
            std::ostringstream hex;
            hex<<std::hex<<std::setfill('0');

            for(size_t j=p+4; j<p+n-2; ++j)
                hex<<std::setw(2)<<int(b[j]);
            std::ostringstream k;
            k<<"unknown_0x"<<std::hex<<std::setw(2)<<std::setfill('0')<<int(cmd);
            kind=k.str();
            f={{"command", std::to_string(cmd)}, {"payload_hex", quote(hex.str())}, {"decoded", "false"}};
        }
        else if(length!=it->second)
        {
            ++lenerr;
            std::ostringstream k;
            k<<"unexpected_length_0x"<<std::hex<<std::setw(2)<<std::setfill('0')<<int(cmd);
            kind=k.str();
            f={{"command", std::to_string(cmd)}, {"length", std::to_string(length)}};
            std::ostringstream hex;
            hex<<std::hex<<std::setfill('0');

            for(size_t j=p+4; j<p+n-2; ++j)
                hex<<std::setw(2)<<int(b[j]);
            f.emplace_back("payload_hex", quote(hex.str()));
            f.emplace_back("decoded", "false");
        }
        else if(!decode(b, p, cmd, kind, f))
        {
            ++p;
            continue;
        }
        // A valid GNSS timestamp establishes the offset between device uptime and UTC.
        if(kind=="gnss"){
            int64_t utc_us=0;
            if(gnss_utc_us(b, p, utc_us)){
                auto timestamp=std::find_if(f.begin(), f.end(), [](const auto& item){ return item.first=="device_timestamp_us"; });
                if(timestamp!=f.end()){
                    sync_device_us=std::stoll(timestamp->second);
                    sync_unix_us=utc_us;
                    utc_offset_us=sync_unix_us-sync_device_us;
                    has_utc_sync=true;
                    ++utc_sync_count;
                }
            }
        }
        auto timestamp=std::find_if(f.begin(), f.end(), [](const auto& item){ return item.first=="device_timestamp_us"; });
        if(timestamp!=f.end()){
            int64_t value=std::stoll(timestamp->second);
            if(has_utc_sync){
                timestamp->second=std::to_string(value+utc_offset_us);
                f.emplace_back("device_timestamp_basis", quote("unix_time_us"));
            } else {
                f.emplace_back("device_timestamp_basis", quote("device_uptime_us"));
            }
        }
        ++counts[kind];
        out<<(first?"":",\n")<<"    {\"kind\": "<<quote(kind)<<", \"values\": "<<fields_json(f)<<"}";
        first=false;
        p+=n;
    }
    uint64_t records=0;

    for(auto&x:counts)
        records+=x.second;
    out<<"\n  ],\n  \"summary\": {\"records\": "<<records<<", \"counts_by_kind\": {";
    bool fc=true;

    for(auto&x:counts)
    {
        if(!fc)
            out<<", ";
        out<<quote(x.first)<<": "<<x.second;
        fc=false;
    }
    out<<"}, \"crc_errors\": "<<crc<<", \"length_errors\": "<<lenerr<<", \"discarded_bytes\": "<<discard<<", \"unknown_commands\": "<<unknown<<", \"trailing_bytes\": "<<(b.size()-p)<<"}\n}\n";
    out<<"}, \"utc_time_sync\": {\"available\": "<<(has_utc_sync?"true":"false")<<", \"count\": "<<utc_sync_count<<", \"first_sync_device_timestamp_us\": "<<(has_utc_sync?std::to_string(sync_device_us):"null")<<", \"first_sync_unix_timestamp_us\": "<<(has_utc_sync?std::to_string(sync_unix_us):"null")<<"}, \"crc_errors\": "<<crc<<", \"length_errors\": "<<lenerr<<", \"discarded_bytes\": "<<discard<<", \"unknown_commands\": "<<unknown<<", \"trailing_bytes\": "<<(b.size()-p)<<"}\n}\n";
    std::cerr<<"Wrote "<<output<<" ("<<records<<" records, "<<crc<<" CRC errors)\n";
}