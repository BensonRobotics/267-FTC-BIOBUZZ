package org.firstinspires.ftc.teamcode.util;

public class MenuOptionExport {
    public final String name;
    public String selection = null;
    public int selectionIdx;
    public double exportedNumber;

    MenuOptionExport(String iname, String iselection, int iIdx) {
        name = iname;
        selection = iselection;
        selectionIdx = iIdx;
    }

    MenuOptionExport(String iname, double inumber) {
        name = iname;
        exportedNumber = inumber;
    }
}
