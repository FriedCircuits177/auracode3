#include "lemlib/api.hpp"
#include "auralib/match_settings.h"
#include "auralib/autonomous.h"
#include "main.h"
#include <vector>

// * The following code is not intended to be modified during competitions. *

enum class AllianceColour {
    Red,
    Blue
};

struct Field {
    int number;
    double red_near;
    double red_far;
    double blue_near;
    double blue_far;
};

struct AutonRoutineData{
    AllianceColour alliance_colour;
    double near_offset;
    double far_offset;
};



std::vector<Field> fields;

// * The following values are intended to be set/tuned at the beginning of a competition. *

void initialise_field_values(){
    fields.push_back({
        1, //field number
        0.0,//red near offset in inches
        0.0, //red far offset in inches
        0.0, //blue near offset in inches
        0.0 //blue far offset in inches
    });
    fields.push_back({
        2, //field number
        0.0,//red near offset in inches
        0.0, //red far offset in inches
        0.0, //blue near offset in inches
        0.0 //blue far offset in inches
    });
}

// * The following are to be changed before each match. *

int active_field = 1;
AllianceColour active_colour = AllianceColour::Red;

void init_auton_data(){
    AutonRoutineData auton_data;
    switch (active_colour){
        case AllianceColour::Red:
            double n_off =
            auton_data = {
                AllianceColour::Red,

            }
            break;
        case AllianceColour::Blue:
            break;
    }
}

//Uncomment the selected autonomous routine within this function to have it run during the match.

void selected_routine(){
    soloAWP();
}
