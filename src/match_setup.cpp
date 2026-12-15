#include "lemlib/api.hpp"
#include "auralib/definitions.h"
#include "auralib/match_setup.h"
#include "auralib/match_settings.h"
#include "auralib/autonomous.h"
#include "main.h"
#include <vector>





// * The following values are intended to be set/tuned at the beginning of a competition. *

void initialise_field_values(){
    fields.push_back({ //field 1!
        0.0,//red near offset in inches
        0.0, //red far offset in inches
        0.0, //blue near offset in inches
        0.0 //blue far offset in inches
    });
    fields.push_back({ //field 2!
        0.0,//red near offset in inches
        0.0, //red far offset in inches
        0.0, //blue near offset in inches
        0.0 //blue far offset in inches
    });
}



void init_auton_data(){
    Field current_field;
    double n_off;
    double f_off;

    switch (active_colour){
        case AllianceColour::Red:
            current_field = fields.at(active_field-1);
            n_off = current_field.red_near;
            f_off = current_field.red_far;
            autonomousData = {
                AllianceColour::Red,
                n_off,
                f_off
            };
            break;
        case AllianceColour::Blue:
            current_field = fields.at(active_field-1);
            n_off = current_field.blue_near;
            f_off = current_field.blue_far;
            autonomousData = {
                AllianceColour::Blue,
                n_off,
                f_off
            };
            break;
    }
}

//Uncomment the selected autonomous routine within this function to have it run during the match.
