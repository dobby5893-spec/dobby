//
// Created by lfc on 2021/3/1.
//

#ifndef SRC_GAZEBO_CSV_READER_HPP
#define SRC_GAZEBO_CSV_READER_HPP

#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iostream>
#include <cmath>

class CsvReader
{
public:
    static bool ReadCsvFile(std::string file_name, std::vector<std::vector<double>> &datas)
    {
        std::fstream file_stream;
        file_stream.open(file_name, std::ios::in);
        if (file_stream.is_open())
        {
            std::string header;
            std::getline(file_stream, header, '\n');
            std::string line;
            while (std::getline(file_stream, line)) {
                std::istringstream row(line);
                std::string field;
                std::vector<double> data;
                try {
                    while (std::getline(row, field, ',')) {
                        std::size_t used = 0;
                        const double value = std::stod(field, &used);
                        if (!std::isfinite(value) ||
                            field.find_first_not_of(" \t\r", used) != std::string::npos) {
                            data.clear();
                            break;
                        }
                        data.push_back(value);
                    }
                } catch (const std::invalid_argument &) {
                    continue;
                } catch (const std::out_of_range &) {
                    continue;
                }
                if (data.size() == 3 && row.eof() && line.back() != ',') {
                    datas.push_back(std::move(data));
                }
            }
            return !file_stream.bad() && !datas.empty();
        }
        else
        {
            std::cerr << "cannot read csv file!" << file_name << "\n";
        }
        return false;
    }
};

#endif // SRC_GAZEBO_CSV_READER_HPP
