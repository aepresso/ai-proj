# Real U.S. freight corridors for the multi-trip benchmark.
# Each route is a fixed interstate path with candidate stops (truck-stop towns) and the
# cumulative miles from the origin. Mileages are approximate interstate distances.
from astar_scheduler import ROUTE

ROUTES = {
    "Dallas -> Houston (I-45)": [
        ("Dallas, TX", 0), ("Ennis, TX", 35), ("Corsicana, TX", 55), ("Fairfield, TX", 95),
        ("Buffalo, TX", 120), ("Madisonville, TX", 160), ("Huntsville, TX", 185),
        ("Conroe, TX", 210), ("Houston, TX", 240),
    ],
    "Atlanta -> Chicago (I-75/I-65)": ROUTE,
    "Chicago -> New York (I-80)": [
        ("Chicago, IL", 0), ("Gary, IN", 30), ("South Bend, IN", 90), ("Elkhart, IN", 105),
        ("Toledo, OH", 245), ("Elyria, OH", 335), ("Youngstown, OH", 410), ("Clarion, PA", 487),
        ("DuBois, PA", 526), ("Milesburg, PA", 583), ("Bloomsburg, PA", 657),
        ("Stroudsburg, PA", 729), ("New York, NY", 800),
    ],
    "Houston -> Atlanta (I-10/I-59/I-20)": [
        ("Houston, TX", 0), ("Beaumont, TX", 85), ("Lake Charles, LA", 145), ("Lafayette, LA", 215),
        ("Baton Rouge, LA", 270), ("Slidell, LA", 355), ("Hattiesburg, MS", 440),
        ("Meridian, MS", 525), ("Tuscaloosa, AL", 615), ("Birmingham, AL", 670),
        ("Anniston, AL", 730), ("Atlanta, GA", 815),
    ],
    "Denver -> Chicago (I-76/I-80)": [
        ("Denver, CO", 0), ("Fort Morgan, CO", 80), ("Sterling, CO", 125), ("Big Springs, NE", 185),
        ("North Platte, NE", 255), ("Kearney, NE", 350), ("Grand Island, NE", 390),
        ("York, NE", 435), ("Lincoln, NE", 485), ("Omaha, NE", 540), ("Des Moines, IA", 675),
        ("Iowa City, IA", 790), ("Davenport, IA", 845), ("Chicago, IL", 1015),
    ],
    "Seattle -> Los Angeles (I-5)": [
        ("Seattle, WA", 0), ("Tacoma, WA", 33), ("Olympia, WA", 60), ("Centralia, WA", 85),
        ("Portland, OR", 174), ("Salem, OR", 221), ("Eugene, OR", 285), ("Roseburg, OR", 355),
        ("Grants Pass, OR", 425), ("Medford, OR", 455), ("Yreka, CA", 510), ("Redding, CA", 605),
        ("Red Bluff, CA", 635), ("Sacramento, CA", 765), ("Stockton, CA", 815),
        ("Santa Nella, CA", 885), ("Coalinga, CA", 950), ("Buttonwillow, CA", 1025),
        ("Lebec, CA", 1080), ("Los Angeles, CA", 1150),
    ],
    "Miami -> New York (I-95)": [
        ("Miami, FL", 0), ("West Palm Beach, FL", 70), ("Fort Pierce, FL", 130),
        ("Melbourne, FL", 190), ("Daytona Beach, FL", 260), ("Jacksonville, FL", 350),
        ("Brunswick, GA", 420), ("Savannah, GA", 490), ("Florence, SC", 655),
        ("Fayetteville, NC", 745), ("Rocky Mount, NC", 840), ("Richmond, VA", 960),
        ("Washington, DC", 1065), ("Baltimore, MD", 1105), ("Philadelphia, PA", 1205),
        ("New York, NY", 1295),
    ],
    "Los Angeles -> Dallas (I-10/I-20)": [
        ("Los Angeles, CA", 0), ("Palm Springs, CA", 110), ("Indio, CA", 130), ("Blythe, CA", 225),
        ("Quartzsite, AZ", 245), ("Phoenix, AZ", 370), ("Casa Grande, AZ", 415),
        ("Tucson, AZ", 485), ("Willcox, AZ", 565), ("Lordsburg, NM", 630), ("Deming, NM", 690),
        ("Las Cruces, NM", 750), ("El Paso, TX", 795), ("Van Horn, TX", 915), ("Pecos, TX", 1005),
        ("Odessa, TX", 1080), ("Midland, TX", 1100), ("Big Spring, TX", 1140),
        ("Abilene, TX", 1250), ("Weatherford, TX", 1385), ("Fort Worth, TX", 1405),
        ("Dallas, TX", 1435),
    ],
    "Los Angeles -> Chicago (I-40/I-44/I-55)": [
        ("Los Angeles, CA", 0), ("Barstow, CA", 115), ("Needles, CA", 260), ("Kingman, AZ", 320),
        ("Flagstaff, AZ", 465), ("Winslow, AZ", 525), ("Gallup, NM", 650),
        ("Albuquerque, NM", 790), ("Santa Rosa, NM", 905), ("Tucumcari, NM", 965),
        ("Amarillo, TX", 1075), ("Shamrock, TX", 1165), ("Elk City, OK", 1200),
        ("Oklahoma City, OK", 1335), ("Tulsa, OK", 1440), ("Joplin, MO", 1555),
        ("Springfield, MO", 1625), ("Rolla, MO", 1735), ("St. Louis, MO", 1830),
        ("Springfield, IL", 1925), ("Bloomington, IL", 1990), ("Joliet, IL", 2085),
        ("Chicago, IL", 2125),
    ],
}
