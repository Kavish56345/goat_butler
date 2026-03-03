# Order message: sent by host to the butler robot on /order topic
# table_ids: list of table names to deliver to, e.g. ["table1", "table2"]
# status:    "new"    -> start a delivery run
#            "cancel" -> cancel the current run

string[] table_ids
string   status
