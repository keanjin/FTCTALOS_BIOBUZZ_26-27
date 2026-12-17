package com.qualcomm.robotcore.util;

public final class RobotLog {
    public static String globalError="";
    public static Throwable loggedError;
    public static void ee(String tag,Throwable error,String message){loggedError=error;}
    public static boolean setGlobalErrorMsg(String message){if(globalError.isEmpty()){globalError=message;return true;}return false;}
    public static void setGlobalErrorMsg(RuntimeException error,String message){setGlobalErrorMsg(message+": "+error.getClass().getSimpleName()+": "+error.getMessage());}
    public static String getGlobalErrorMsg(){return globalError;}
    public static void clearGlobalErrorMsg(){globalError="";loggedError=null;}
}
